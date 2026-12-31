#include "PointCloudView.h"
#include "PointCloudColorizer.h"
#include "PointCloudEdlRenderer.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <QMouseEvent>
#include <QKeyEvent>
#include <QLineF>
#include <QPainter>
#include <QPen>
#include <QPointF>
#include <QRectF>
#include <QLinearGradient>
#include <QMatrix3x3>
#include <QApplication>
#include <QOpenGLFunctions>
#include <QOpenGLContext>
#include <QVarLengthArray>
#include <QMimeData>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QDebug>
#include <QPointer>
#include <QStringList>
#include <QThread>
#include <QUrl>
#include <QVector4D>
#include <QtMath>
#include <QtConcurrent/QtConcurrentRun>

namespace {

struct VoxelCubeVertex {
    float x;
    float y;
    float z;
    float nx;
    float ny;
    float nz;
};

class ScopedOpenGLContext
{
public:
    explicit ScopedOpenGLContext(QOpenGLWidget* widget)
        : m_widget(widget)
    {
        QOpenGLContext* widgetContext = widget ? widget->context() : nullptr;
        if (widgetContext && QOpenGLContext::currentContext() != widgetContext) {
            widget->makeCurrent();
            m_madeCurrent = true;
        }
    }

    ~ScopedOpenGLContext()
    {
        if (m_madeCurrent) {
            m_widget->doneCurrent();
        }
    }

private:
    QOpenGLWidget* m_widget = nullptr;
    bool m_madeCurrent = false;
};

constexpr float kDefaultCameraDistance = 25.0f;
constexpr float kDefaultNearPlane = 0.1f;
constexpr float kMinimumNearPlane = 0.005f;
constexpr float kNearPlaneDistanceRatio = 0.05f;
constexpr float kGridRangeFadeStart = 0.8f;
constexpr float kGridDensityFadeStartPx = 8.0f;
constexpr float kGridDensityFadeEndPx = 2.0f;

float gridFade(float value, float start, float end)
{
    const float t = std::clamp((value - start) / (end - start), 0.0f, 1.0f);
    return 1.0f - t * t * (3.0f - 2.0f * t);
}

constexpr float kSlamFollowLookAheadM = 4.0f;
constexpr float kSlamFollowTargetHeightM = 0.5f;
constexpr float kSlamFollowPositionSmoothingSeconds = 0.12f;
constexpr float kSlamFollowOrientationSmoothingSeconds = 0.22f;
constexpr float kSlamFollowOrbitSensitivityDeg = 0.3f;
constexpr float kSlamFollowMinDistanceM = 0.5f;

bool isSupportedPlaybackDropFile(const QString& filePath)
{
    return filePath.endsWith(QStringLiteral(".lvx"), Qt::CaseInsensitive) ||
           filePath.endsWith(QStringLiteral(".lvx2"), Qt::CaseInsensitive) ||
           filePath.endsWith(QStringLiteral(".pcap"), Qt::CaseInsensitive) ||
           filePath.endsWith(QStringLiteral(".pcapng"), Qt::CaseInsensitive) ||
           filePath.endsWith(QStringLiteral(".cap"), Qt::CaseInsensitive) ||
           filePath.endsWith(QStringLiteral(".bag"), Qt::CaseInsensitive) ||
           filePath.endsWith(QStringLiteral(".db3"), Qt::CaseInsensitive) ||
           filePath.endsWith(QStringLiteral(".mcap"), Qt::CaseInsensitive) ||
           filePath.endsWith(QStringLiteral(".yaml"), Qt::CaseInsensitive) ||
           filePath.endsWith(QStringLiteral(".yml"), Qt::CaseInsensitive);
}

QStringList supportedPlaybackDropFiles(const QMimeData* mimeData)
{
    QStringList files;
    if (!mimeData || !mimeData->hasUrls()) {
        return files;
    }

    const QList<QUrl> urls = mimeData->urls();
    for (const QUrl& url : urls) {
        if (!url.isLocalFile()) {
            continue;
        }
        const QString localFile = url.toLocalFile();
        if (isSupportedPlaybackDropFile(localFile)) {
            files.append(localFile);
        }
    }
    return files;
}

StlRenderVertex transformDeviceModelVertex(const StlModel::Vertex& vertex,
                                           bool sourceXReversed,
                                           float sourceUnitToMeters)
{
    return {
        (sourceXReversed ? vertex.x : -vertex.x) * sourceUnitToMeters,
        vertex.z * sourceUnitToMeters,
        vertex.y * sourceUnitToMeters,
        0.72f,
        0.76f,
        0.78f,
        0.0f,
        0.0f,
        1.0f
    };
}

QVector<StlRenderVertex> transformDeviceModelVertices(const QVector<StlModel::Vertex>& vertices,
                                                      bool sourceXReversed,
                                                      float sourceUnitToMeters)
{
    QVector<StlRenderVertex> transformed;
    transformed.reserve(vertices.size());
    for (int i = 0; i + 2 < vertices.size(); i += 3) {
        StlRenderVertex a = transformDeviceModelVertex(vertices.at(i), sourceXReversed, sourceUnitToMeters);
        StlRenderVertex b = transformDeviceModelVertex(vertices.at(i + 1), sourceXReversed, sourceUnitToMeters);
        StlRenderVertex c = transformDeviceModelVertex(vertices.at(i + 2), sourceXReversed, sourceUnitToMeters);
        QVector3D normal = QVector3D::crossProduct(
            QVector3D(b.x - a.x, b.y - a.y, b.z - a.z),
            QVector3D(c.x - a.x, c.y - a.y, c.z - a.z));
        if (normal.lengthSquared() > 0.0f) {
            normal.normalize();
        } else {
            normal = QVector3D(0.0f, 0.0f, 1.0f);
        }
        for (StlRenderVertex* vertex : {&a, &b, &c}) {
            vertex->nx = normal.x();
            vertex->ny = normal.y();
            vertex->nz = normal.z();
            transformed.push_back(*vertex);
        }
    }
    return transformed;
}

void applyDeviceModelPose(QVector<StlRenderVertex>& vertices, const QMatrix4x4& worldFromDevice)
{
    for (StlRenderVertex& vertex : vertices) {
        const QVector3D position = worldFromDevice.map(QVector3D(vertex.x, vertex.y, vertex.z));
        QVector3D normal = worldFromDevice.mapVector(QVector3D(vertex.nx, vertex.ny, vertex.nz));
        normal.normalize();
        vertex.x = position.x();
        vertex.y = position.y();
        vertex.z = position.z();
        vertex.nx = normal.x();
        vertex.ny = normal.y();
        vertex.nz = normal.z();
    }
}

bool uploadPointCloudBuffer(QOpenGLWidget* widget,
                            QOpenGLShaderProgram* program,
                            const QVector<PointCloudPoint>& points,
                            QOpenGLBuffer& vbo,
                            QOpenGLVertexArrayObject& vao,
                            qsizetype& capacityBytes,
                            int& pointCount)
{
    pointCount = points.size();
    if (!program || !widget || !widget->context()) {
        return false;
    }

    ScopedOpenGLContext current(widget);
    if (QOpenGLContext::currentContext() != widget->context()) {
        return false;
    }

    if (!vao.isCreated()) {
        vao.create();
    }
    vao.bind();
    if (!vbo.isCreated()) {
        vbo.create();
        vbo.setUsagePattern(QOpenGLBuffer::DynamicDraw);
    }
    vbo.bind();
    program->bind();

    const qsizetype byteCount = points.size() * qsizetype(sizeof(PointCloudPoint));
    if (byteCount == 0) {
        vbo.allocate(0);
        capacityBytes = 0;
    } else if (byteCount > capacityBytes) {
        vbo.allocate(points.constData(), static_cast<int>(byteCount));
        capacityBytes = byteCount;
    } else {
        vbo.write(0, points.constData(), static_cast<int>(byteCount));
    }

    program->enableAttributeArray(0);
    program->setAttributeBuffer(0, GL_FLOAT, offsetof(PointCloudPoint, x), 3, sizeof(PointCloudPoint));
    program->enableAttributeArray(1);
    program->setAttributeBuffer(1, GL_FLOAT, offsetof(PointCloudPoint, r), 3, sizeof(PointCloudPoint));
    vbo.release();
    vao.release();
    program->release();
    return true;
}

bool uploadSlamRenderBuffer(QOpenGLWidget* widget,
                            QOpenGLShaderProgram* program,
                            const QVector<SlamRenderVertex>& vertices,
                            QOpenGLBuffer& vbo,
                            QOpenGLVertexArrayObject& vao,
                            qsizetype& capacityBytes,
                            int& vertexCount)
{
    vertexCount = vertices.size();
    if (!program || !widget || !widget->context()) {
        return false;
    }
    if (QOpenGLContext::currentContext() != widget->context()) {
        return false;
    }

    if (!vao.isCreated()) {
        vao.create();
    }
    vao.bind();
    if (!vbo.isCreated()) {
        vbo.create();
        vbo.setUsagePattern(QOpenGLBuffer::DynamicDraw);
    }
    vbo.bind();

    const qsizetype byteCount = vertices.size() * qsizetype(sizeof(SlamRenderVertex));
    if (byteCount == 0) {
        vbo.allocate(0);
        capacityBytes = 0;
    } else if (byteCount > capacityBytes) {
        vbo.allocate(vertices.constData(), static_cast<int>(byteCount));
        capacityBytes = byteCount;
    } else {
        vbo.write(0, vertices.constData(), static_cast<int>(byteCount));
    }

    program->enableAttributeArray(0);
    program->setAttributeBuffer(0, GL_FLOAT, offsetof(SlamRenderVertex, x), 3, sizeof(SlamRenderVertex));
    program->enableAttributeArray(1);
    program->setAttributeBuffer(1, GL_FLOAT, offsetof(SlamRenderVertex, r), 3, sizeof(SlamRenderVertex));
    vbo.release();
    vao.release();
    return true;
}

QVector<SlamRenderVertex> clipSlamRenderVertices(
    const QVector<SlamRenderVertex>& vertices,
    const PointCloudCrossSection::State& state)
{
    QVector<SlamRenderVertex> clipped;
    clipped.reserve(vertices.size());
    for (const SlamRenderVertex& vertex : vertices) {
        if (PointCloudCrossSection::containsPoint(QVector3D(vertex.x, vertex.y, vertex.z), state)) {
            clipped.push_back(vertex);
        }
    }
    return clipped;
}

bool slamWorldFrameBounds(const SlamRenderSnapshot& snapshot,
                          QVector3D& minPoint,
                          QVector3D& maxPoint)
{
    if (snapshot.worldFrameVertices.isEmpty()) {
        return false;
    }

    const SlamRenderVertex& first = snapshot.worldFrameVertices.first();
    minPoint = QVector3D(first.x, first.y, first.z);
    maxPoint = minPoint;
    for (const SlamRenderVertex& vertex : snapshot.worldFrameVertices) {
        minPoint.setX(std::min(minPoint.x(), vertex.x));
        minPoint.setY(std::min(minPoint.y(), vertex.y));
        minPoint.setZ(std::min(minPoint.z(), vertex.z));
        maxPoint.setX(std::max(maxPoint.x(), vertex.x));
        maxPoint.setY(std::max(maxPoint.y(), vertex.y));
        maxPoint.setZ(std::max(maxPoint.z(), vertex.z));
    }
    return true;
}

int clippedSlamWorldFramePointCount(const SlamRenderSnapshot& snapshot,
                                    const PointCloudCrossSection::State& state)
{
    int count = 0;
    for (const SlamRenderVertex& vertex : snapshot.worldFrameVertices) {
        if (PointCloudCrossSection::containsPoint(QVector3D(vertex.x, vertex.y, vertex.z), state)) {
            ++count;
        }
    }
    return count;
}

struct SegmentPointSnapshot {
    quint64 segmentId = 0;
    bool singleBuffer = false;
    QVector<PointCloudPoint> points;
};

struct ClipSegmentResult {
    quint64 segmentId = 0;
    bool singleBuffer = false;
    QVector<PointCloudPoint> clippedPoints;
};

struct ClipJobResult {
    quint64 generation = 0;
    bool fullWindow = false;
    QVector<ClipSegmentResult> segments;
};

struct SelectionSegmentResult {
    quint64 segmentId = 0;
    bool singleBuffer = false;
    QVector<PointCloudPoint> selectedPoints;
};

struct SelectionJobResult {
    quint64 generation = 0;
    QVector<SelectionSegmentResult> segments;
};

struct SelectionPublishResult {
    quint64 generation = 0;
    QVector<PointCloudPoint> points;
    int zeroPointCount = 0;
};

struct ProjectedScreenPoint {
    float x = 0.0f;
    float y = 0.0f;
};

float clipPlaneDistance(const QVector4D& point, int plane)
{
    switch (plane) {
    case 0:
        return point.x() + point.w();
    case 1:
        return point.w() - point.x();
    case 2:
        return point.y() + point.w();
    case 3:
        return point.w() - point.y();
    case 4:
        return point.z() + point.w();
    case 5:
        return point.w() - point.z();
    default:
        return -1.0f;
    }
}

bool clipHomogeneousSegment(QVector4D& a, QVector4D& b)
{
    for (int plane = 0; plane < 6; ++plane) {
        float da = clipPlaneDistance(a, plane);
        float db = clipPlaneDistance(b, plane);
        if (da < 0.0f && db < 0.0f) {
            return false;
        }
        if (da < 0.0f || db < 0.0f) {
            const float t = da / (da - db);
            const QVector4D p = a + (b - a) * t;
            if (da < 0.0f) {
                a = p;
            } else {
                b = p;
            }
        }
    }
    return a.w() > 0.0f && b.w() > 0.0f;
}

QPointF clipToScreenPoint(const QVector4D& clip, int viewportW, int viewportH)
{
    const QVector3D ndc = clip.toVector3DAffine();
    return QPointF((ndc.x() * 0.5f + 0.5f) * float(viewportW),
                   (1.0f - (ndc.y() * 0.5f + 0.5f)) * float(viewportH));
}

bool projectClippedSegmentToScreen(const QVector3D& worldA,
                                   const QVector3D& worldB,
                                   const QMatrix4x4& mvp,
                                   int viewportW,
                                   int viewportH,
                                   QPointF& screenA,
                                   QPointF& screenB)
{
    if (viewportW <= 0 || viewportH <= 0) {
        return false;
    }

    QVector4D clipA = mvp * QVector4D(worldA, 1.0f);
    QVector4D clipB = mvp * QVector4D(worldB, 1.0f);
    if (!clipHomogeneousSegment(clipA, clipB)) {
        return false;
    }

    screenA = clipToScreenPoint(clipA, viewportW, viewportH);
    screenB = clipToScreenPoint(clipB, viewportW, viewportH);
    return true;
}

bool projectVisiblePointToScreen(const QVector4D& hp,
                                 const QMatrix4x4& mvp,
                                 int viewportW,
                                 int viewportH,
                                 ProjectedScreenPoint& projected)
{
    if (viewportW <= 0 || viewportH <= 0) {
        return false;
    }

    const QVector4D clip = mvp * hp;
    if (clip.w() <= 0.0f) {
        return false;
    }

    const QVector3D ndc = clip.toVector3DAffine();
    if (ndc.x() < -1.0f || ndc.x() > 1.0f ||
        ndc.y() < -1.0f || ndc.y() > 1.0f ||
        ndc.z() < -1.0f || ndc.z() > 1.0f) {
        return false;
    }

    projected.x = (ndc.x() * 0.5f + 0.5f) * float(viewportW);
    projected.y = (1.0f - (ndc.y() * 0.5f + 0.5f)) * float(viewportH);
    return true;
}

bool containsSelectionPoint(const PointCloudPoint& point, const PointCloudView::SelectionRegion& region)
{
    if (!region.valid || region.viewportW <= 0 || region.viewportH <= 0) {
        return false;
    }
    const QVector4D hp(point.x, point.y, point.z, 1.0f);
    ProjectedScreenPoint projected;
    if (!projectVisiblePointToScreen(hp, region.mvp, region.viewportW, region.viewportH, projected)) {
        return false;
    }
    const bool inBounds = projected.x >= region.rect.left() && projected.x <= region.rect.right() &&
                          projected.y >= region.rect.top() && projected.y <= region.rect.bottom();
    if (!inBounds) return false;
    if (region.edges.isEmpty()) return true;
    bool inside = false;
    for (const auto& edge : region.edges.at(int(projected.y) - region.rect.top())) {
        const double crossing = edge.x1() + (projected.y - edge.y1()) * edge.dx() / edge.dy();
        if (projected.x < crossing) inside = !inside;
    }
    return inside;
}

QVector<PointCloudPoint> selectPointsInRegion(const QVector<PointCloudPoint>& points,
                                              const PointCloudView::SelectionRegion& region)
{
    QVector<PointCloudPoint> selected;
    selected.reserve(std::min<int>(int(points.size()), 4096));
    for (const PointCloudPoint& point : points) {
        if (containsSelectionPoint(point, region)) {
            selected.push_back(point);
        }
    }
    return selected;
}

int zeroPointCount(const QVector<PointCloudPoint>& points)
{
    int count = 0;
    for (const PointCloudPoint& point : points) {
        if (point.x == 0.0f && point.y == 0.0f && point.z == 0.0f) {
            ++count;
        }
    }
    return count;
}

} // namespace

// PointCloudView 实现
PointCloudView::PointCloudView(QWidget *parent)
    : QOpenGLWidget(parent)
    , m_program(nullptr)
    , m_distance(kDefaultCameraDistance)
    , m_rotation(0, 0, 0)
    , m_orientation() // identity
    , m_target(0, 0, 0)
    , m_viewerPosition(0, 0, 25)
    , m_activeButton(Qt::NoButton)
    , m_mousePressed(false)
    , m_pointSize(2.0f)
    , m_selecting(false)
    , m_selStart(QPoint())
    , m_selEnd(QPoint())
    , m_selectionModeEnabled(false)
    , m_gridVisible(true)
{
    setFocusPolicy(Qt::StrongFocus);
    m_flightTimer.setTimerType(Qt::PreciseTimer);
    m_flightTimer.setInterval(10); // Allow scheduling headroom for 90 FPS.
    connect(&m_flightTimer, &QTimer::timeout, this, [this] { update(); });
    m_flightSpeedHint.setSingleShot(true);
    m_flightSpeedHint.setInterval(1500);
    connect(&m_flightSpeedHint, &QTimer::timeout, this, [this] { update(); });
    setAcceptDrops(true);
    // 默认视角：X 向上、Y 向左、Z 向外（斜45°视角看向Z轴）
    m_orientation = QQuaternion::fromAxisAndAngle(QVector3D(1, 0, 0), -60.0f)
                * QQuaternion::fromAxisAndAngle(QVector3D(0, 0, 1), 90.0f);
    syncViewerPositionFromOrbit();

    m_crossSectionClipDebounceTimer = new QTimer(this);
    m_crossSectionClipDebounceTimer->setSingleShot(true);
    m_crossSectionClipDebounceTimer->setInterval(0);
    connect(m_crossSectionClipDebounceTimer, &QTimer::timeout, this, &PointCloudView::startCrossSectionClipJob);

    m_selectionPublishDebounceTimer = new QTimer(this);
    m_selectionPublishDebounceTimer->setSingleShot(true);
    m_selectionPublishDebounceTimer->setInterval(150);
    connect(m_selectionPublishDebounceTimer, &QTimer::timeout, this, &PointCloudView::startSelectionPublishJob);

    m_slamFollowSmoothingTimer = new QTimer(this);
    m_slamFollowSmoothingTimer->setTimerType(Qt::PreciseTimer);
    m_slamFollowSmoothingTimer->setInterval(16);
    connect(m_slamFollowSmoothingTimer, &QTimer::timeout,
            this, &PointCloudView::advanceSlamFollowSmoothing);
}

PointCloudView::~PointCloudView()
{
    const bool hasContext = context() != nullptr;
    if (hasContext) {
        makeCurrent();
    }
    if (m_edlRenderer) {
        m_edlRenderer->destroy();
        m_edlRenderer.reset();
    }
    if (m_segmentPaletteTexture) glDeleteTextures(1, &m_segmentPaletteTexture);
    m_stlModelVbo.destroy();
    m_stlModelVao.destroy();
    m_crossSectionTriangleVbo.destroy();
    m_crossSectionTriangleVao.destroy();
    m_crossSectionVbo.destroy();
    m_crossSectionVao.destroy();
    destroySlamRenderOverlay();
    m_backgroundVbo.destroy();
    m_backgroundVao.destroy();
    m_gridVao.destroy();
    delete m_gridProgram;
    m_axesVbo.destroy();
    m_axesVao.destroy();
    destroyPointCloudSegments();
    m_selectionVbo.destroy();
    m_selectionVao.destroy();
    m_vbo.destroy();
    m_vao.destroy();
    m_freeDomVoxelCubeVbo.destroy();
    if (m_program) {
        delete m_program;
        m_program = nullptr;
    }
    if (m_backgroundProgram) {
        delete m_backgroundProgram;
        m_backgroundProgram = nullptr;
    }
    if (m_voxelProgram) {
        delete m_voxelProgram;
        m_voxelProgram = nullptr;
    }
    if (hasContext) {
        doneCurrent();
    }
}

void PointCloudView::setSlamRenderSnapshot(const SlamRenderSnapshot& snapshot)
{
    Q_ASSERT(qApp);
    Q_ASSERT(QThread::currentThread() == qApp->thread());
    m_slamRenderSnapshot = snapshot;
    setSlamFollowPose(snapshot.currentPose);
    m_slamRenderUploadPending = true;
    bool hasPrimaryPointCloud = false;
    {
        QMutexLocker locker(&m_pointsMutex);
        hasPrimaryPointCloud = !m_points.isEmpty() || !m_pointCloudSegments.empty();
    }
    if (m_crossSectionState.enabled &&
        m_crossSectionState.initialized &&
        m_crossSectionState.sourcePoints.isEmpty() &&
        !hasPrimaryPointCloud) {
        emit crossSectionChanged(
            clippedSlamWorldFramePointCount(m_slamRenderSnapshot, m_crossSectionState),
            m_slamRenderSnapshot.worldFrameVertices.size());
    }
    update();
}

void PointCloudView::setSlamPoseAxisVertices(const QVector<SlamRenderVertex>& vertices)
{
    Q_ASSERT(qApp);
    Q_ASSERT(QThread::currentThread() == qApp->thread());
    m_slamRenderSnapshot.poseAxisVertices = vertices;
    m_slamPoseAxisUploadPending = true;
    update();
}

void PointCloudView::clearSlamRenderOverlay()
{
    Q_ASSERT(qApp);
    Q_ASSERT(QThread::currentThread() == qApp->thread());
    m_slamRenderSnapshot = SlamRenderSnapshot();
    setSlamFollowPose(SlamRenderPose());
    m_slamRenderUploadPending = true;
    update();
}

// 选点：在屏幕区域内找最近点（优先屏幕距离，其次视空间深度）
bool PointCloudView::pickNearestPoint(const QPoint& pos, PointCloudPoint& picked, int pixelRadius)
{
    QMatrix4x4 mvp = m_projection * m_modelView;
    float dpr = devicePixelRatioF();
    int effectiveRadius = std::max(pixelRadius, int(std::round((m_pointSize / std::max(1.0f, dpr)) * 1.8f)));
    float radiusSq = float(effectiveRadius * effectiveRadius);
    float bestDistSq = std::numeric_limits<float>::max();
    float bestZ = std::numeric_limits<float>::lowest();
    bool found = false;
    forEachDisplayedPoint([&](const PointCloudPoint& p) {
        QVector4D hp(p.x, p.y, p.z, 1.0f);
        ProjectedScreenPoint projected;
        if (!projectVisiblePointToScreen(hp, mvp, width(), height(), projected)) {
            return true;
        }
        float dx = projected.x - pos.x();
        float dy = projected.y - pos.y();
        float distSq = dx*dx + dy*dy;
        if (distSq <= radiusSq) {
            float vz = (m_modelView * hp).z();
            if (distSq < bestDistSq || (std::abs(distSq - bestDistSq) < 1e-3f && vz > bestZ)) {
                bestDistSq = distSq;
                bestZ = vz;
                picked = p;
                found = true;
            }
        }
        return true;
    });
    return found;
}

QVector3D PointCloudView::Measurement::position(int index) const
{
    const auto& p = points.at(index);
    return QVector3D(p.x, p.y, p.z);
}

QString PointCloudView::Measurement::angleText(int vertex) const
{
    if (!complete()) return QStringLiteral("—");
    const auto center = position(vertex);
    const auto u = position((vertex + 1) % 3) - center;
    const auto v = position((vertex + 2) % 3) - center;
    const double radians = std::atan2(double(QVector3D::crossProduct(u, v).length()),
                                      double(QVector3D::dotProduct(u, v)));
    return QString::number(qRadiansToDegrees(radians), 'f', 2) + "°";
}

QString PointCloudView::Measurement::resultText() const
{
    if (!complete()) return QStringLiteral("—");
    if (tool == MeasureTool::Angle)
        return QString("∠A %1　∠B %2　∠C %3").arg(angleText(0), angleText(1), angleText(2));
    const double length = tool == MeasureTool::Point ? position(0).length() : (position(1) - position(0)).length();
    return QString::number(length, 'f', 3) + " m";
}

void PointCloudView::setMeasurementModeEnabled(bool enabled)
{
    m_measureMode = enabled;
    setCursor(enabled ? Qt::CrossCursor : Qt::ArrowCursor);
    if (!enabled) {
        m_measureClickPending = false;
        m_measurement.points.clear();
        update();
    }
}

void PointCloudView::setMeasureTool(MeasureTool tool)
{
    if (tool == m_measurement.tool) return;
    m_measureClickPending = false;
    m_measurement.tool = tool;
    m_measurement.points.clear();
    update();
}

void PointCloudView::mouseDoubleClickEvent(QMouseEvent *event)
{
    if (m_selecting && m_selectionShape == SelectionShape::Polygon) {
        if (event->button() == Qt::LeftButton) finishSelection();
        return;
    }
    if (m_measureMode || (m_selectionModeEnabled && (event->modifiers() & Qt::ControlModifier))) return;
    if (m_projectionMode == ProjectionMode::SlamPoseFollow && m_slamFollowPoseValid) {
        return;
    }
    if (event->button() == Qt::LeftButton) {
        PointCloudPoint picked;
        if (pickNearestPoint(event->pos(), picked)) {
            const QVector3D pickedWorld(picked.x, picked.y, picked.z);
            if (m_projectionMode == ProjectionMode::Flight) {
                const QVector3D toPoint = pickedWorld - m_viewerPosition;
                const float pickedDistance = toPoint.length();
                if (pickedDistance > 1e-3f) {
                    m_distance = std::clamp(pickedDistance * 0.5f, 1.0f, maximumCameraDistance());
                    m_viewerPosition = pickedWorld - toPoint.normalized() * m_distance;
                    m_target = pickedWorld;
                    update();
                }
                return;
            }
            // 核心改变：将双击的点设为新的旋转和缩放中心
            m_target = pickedWorld;
            
            // 细节优化：双击通常是为了看局部，稍微拉近距离
            m_distance = qMax(1.0f, m_distance * 0.5f); 
            
            update();
        }
    }
}

void PointCloudView::initializeGL()
{
    initializeOpenGLFunctions();
    GLint flags = 0;
    glGetIntegerv(GL_CONTEXT_FLAGS, &flags);
    if (!(flags & GL_CONTEXT_FLAG_FORWARD_COMPATIBLE_BIT)) {
        GLfloat range[2];
        glGetFloatv(GL_ALIASED_LINE_WIDTH_RANGE, range);
        m_maxLineWidth = range[1];
    }
    glClearColor(m_backgroundTopColor.redF(), m_backgroundTopColor.greenF(), m_backgroundTopColor.blueF(), 1.0f);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_PROGRAM_POINT_SIZE);
    glEnable(GL_MULTISAMPLE);
    glPointSize(2.0f);
    
    setupShaders();
    m_edlRenderer = std::make_unique<PointCloudEdlRenderer>();
    m_edlRenderer->initialize();
    setupBackgroundBuffers();
    setupBuffers();
    setupAxesBuffers();
    setupGridBuffers();
    setupCrossSectionBuffers();
    setupStlModelBuffers();
    setupFreeDomVoxelBuffers();
}

void PointCloudView::setupShaders()
{
    const char *vertexShaderSource = R"(
        #version 330 core
        layout(location = 0) in vec3 aPos;
        layout(location = 1) in vec3 aColor;
        layout(location = 2) in vec3 aNormal;
        layout(location = 3) in float aSegment;
        uniform int uCorrectSegments;
        uniform int uIndexedColor;
        uniform sampler2D uSegmentPalette;
        uniform mat4 uCorrections[48];
        uniform int uWorldColor;
        uniform vec2 uWorldRange;
        uniform vec3 uElevation[33];

        // 正常渲染用的矩阵
        uniform mat4 modelView;
        uniform mat4 projection;
        uniform mat3 normalMatrix;
        uniform float uPointSize;
        uniform int uModelLighting;

        // 框选专用的 Uniform (来自 m_selectionLocked == true 时)
        uniform int uPersistEnabled;
        uniform mat4 uSelMVP;
        uniform vec4 uPersistRect;  // x0, y0, x1, y1
        uniform vec2 uViewport;     // 宽度, 高度

        // 传给片元着色器的变量
        out vec3 vColor;
        out vec3 vNormal;
        out vec3 vViewPosition;
        flat out int vIsSelected; // 【关键】flat 关键字表示这个整数不需要插值，原样传给片元

        void main() {
            // 1. 常规的顶点位置计算 (为了屏幕显示)
            vec4 world = vec4(aPos, 1.0);
            if (uCorrectSegments != 0)
                world = uCorrections[int(aSegment)] * world;
            vec4 viewPosition = modelView * world;
            gl_Position = projection * viewPosition;
            gl_PointSize = uPointSize;
            vColor = uIndexedColor != 0
                ? texelFetch(uSegmentPalette, ivec2(int(aColor.x), 0), 0).rgb : aColor;
            if (uCorrectSegments != 0 && uWorldColor != 0) {
                float value = uWorldColor == 1 ? length(world.xyz) : world.z;
                float t = clamp((value - uWorldRange.x) / (uWorldRange.y - uWorldRange.x), 0., 1.);
                if (uWorldColor == 1) {
                    vColor = clamp(vec3(4.*t-2., min(4.*t,4.-4.*t), 2.-4.*t), 0., 1.);
                } else {
                    int lo = min(31, int(t * 32.));
                    vColor = mix(uElevation[lo], uElevation[lo+1], t * 32. - float(lo));
                }
            }
            vNormal = normalize(normalMatrix * aNormal);
            vViewPosition = viewPosition.xyz;
            
            // 2. 默认未选中
            vIsSelected = 0;

            // 3. 框选判断逻辑 (只在这里算一次！)
            if (uPersistEnabled == 1) {
                // 使用框选瞬间的视角矩阵计算该点的位置
                vec4 selClip = uSelMVP * world;
                
                // 排除在摄像机背后的点
                if (selClip.w > 0.0) {
                    // 转换为归一化设备坐标 (NDC)
                    vec3 ndc = selClip.xyz / selClip.w;
                    
                    // 映射到屏幕坐标 (注意：这里的公式必须和 point_widget.cpp 中 pickNearestPoint 的逻辑完全一致)
                    float screenX = (ndc.x * 0.5 + 0.5) * uViewport.x;
                    float screenY = (1.0 - (ndc.y * 0.5 + 0.5)) * uViewport.y; // Y 轴翻转
                    
                    // 判断是否在鼠标画出的矩形范围内
                    if (screenX >= uPersistRect.x && screenX <= uPersistRect.z &&
                        screenY >= uPersistRect.y && screenY <= uPersistRect.w) {
                        vIsSelected = 1; // 标记为选中
                    }
                }
            }
        }
    )";

    const char *fragmentShaderSource = R"(
        #version 330 core
        in vec3 vColor;
        in vec3 vNormal;
        in vec3 vViewPosition;
        flat in int vIsSelected; // 接收顶点着色器传来的判断结果

        uniform int uModelLighting;
        uniform int uPointPrimitive;
        uniform int uEdlEligible;
        uniform int uEdlPass;
        uniform int uRoundPointSplat;
        uniform float uPointOpacity;

        layout(location = 0) out vec4 SceneColor;

        void main() {
            if (uPointPrimitive == 1 && uRoundPointSplat == 1) {
                vec2 coord = gl_PointCoord * 2.0 - 1.0;
                if (dot(coord, coord) > 1.0) {
                    discard;
                }
            }

            vec3 color = vColor;
            if (vIsSelected == 1) {
                color = vec3(1.0, 0.0, 0.0);
            } else if (uModelLighting == 1) {
                vec3 normal = normalize(vNormal);
                vec3 viewDir = normalize(-vViewPosition);
                vec3 keyLight = normalize(vec3(-0.45, 0.35, 0.82));
                vec3 fillLight = normalize(vec3(0.68, -0.32, 0.52));
                float diffuse = 0.46 * max(dot(normal, keyLight), 0.0)
                              + 0.22 * max(dot(normal, fillLight), 0.0);
                vec3 halfDir = normalize(keyLight + viewDir);
                float specular = 0.10 * pow(max(dot(normal, halfDir), 0.0), 32.0);
                color = clamp(vColor * (0.36 + diffuse) + vec3(specular), 0.0, 1.0);
            }

            float category = uEdlPass == 1
                ? (uEdlEligible == 1 ? 1.0 : 0.5)
                : 1.0;
            SceneColor = vec4(color, category * (uPointPrimitive == 1 ? uPointOpacity : 1.0));
        }
    )";

    m_program = new QOpenGLShaderProgram();
    m_program->addShaderFromSourceCode(QOpenGLShader::Vertex, vertexShaderSource);
    m_program->addShaderFromSourceCode(QOpenGLShader::Fragment, fragmentShaderSource);
    m_program->link();

    const char* voxelVertexShaderSource = R"(
        #version 330 core
        layout(location = 0) in vec3 aCubePosition;
        layout(location = 1) in vec3 aCubeNormal;
        layout(location = 3) in vec3 aInstancePosition;
        layout(location = 4) in vec3 aInstanceColor;

        uniform mat4 modelView;
        uniform mat4 projection;
        uniform mat3 normalMatrix;
        uniform float uVoxelSizeM;

        out vec3 vColor;
        out vec3 vNormal;
        out vec3 vViewPosition;
        out vec3 vCubePosition;
        flat out vec3 vCubeNormal;

        void main() {
            vec3 worldPosition = aInstancePosition + aCubePosition * uVoxelSizeM;
            vec4 viewPosition = modelView * vec4(worldPosition, 1.0);
            gl_Position = projection * viewPosition;
            vColor = aInstanceColor;
            vNormal = normalize(normalMatrix * aCubeNormal);
            vViewPosition = viewPosition.xyz;
            vCubePosition = aCubePosition;
            vCubeNormal = aCubeNormal;
        }
    )";

    const char* voxelFragmentShaderSource = R"(
        #version 330 core
        in vec3 vColor;
        in vec3 vNormal;
        in vec3 vViewPosition;
        in vec3 vCubePosition;
        flat in vec3 vCubeNormal;
        layout(location = 0) out vec4 SceneColor;

        float voxelBorderMask() {
            vec3 faceNormal = abs(vCubeNormal);
            vec2 facePosition;
            if (faceNormal.x > 0.5) {
                facePosition = vCubePosition.yz;
            } else if (faceNormal.y > 0.5) {
                facePosition = vCubePosition.xz;
            } else {
                facePosition = vCubePosition.xy;
            }

            float edgeDistance = 0.5 - max(abs(facePosition.x), abs(facePosition.y));
            float edgeDerivative = max(fwidth(edgeDistance), 0.000001);
            float edgeMask = 1.0 - smoothstep(0.0, edgeDerivative * 0.8, edgeDistance);

            float faceDerivative = max(fwidth(facePosition.x), fwidth(facePosition.y));
            float projectedVoxelPixels = 1.0 / max(faceDerivative, 0.000001);
            float distanceFade = smoothstep(3.0, 6.0, projectedVoxelPixels);
            return edgeMask * distanceFade;
        }

        void main() {
            vec3 normal = normalize(vNormal);
            vec3 viewDir = normalize(-vViewPosition);
            vec3 keyLight = normalize(vec3(-0.45, 0.35, 0.82));
            vec3 fillLight = normalize(vec3(0.68, -0.32, 0.52));
            float diffuse = 0.46 * max(dot(normal, keyLight), 0.0)
                          + 0.22 * max(dot(normal, fillLight), 0.0);
            vec3 halfDir = normalize(keyLight + viewDir);
            float specular = 0.10 * pow(max(dot(normal, halfDir), 0.0), 32.0);
            vec3 color = clamp(vColor * (0.36 + diffuse) + vec3(specular), 0.0, 1.0);
            color *= 1.0 - 0.34 * voxelBorderMask();
            SceneColor = vec4(color, 1.0);
        }
    )";

    m_voxelProgram = new QOpenGLShaderProgram();
    m_voxelProgram->addShaderFromSourceCode(QOpenGLShader::Vertex, voxelVertexShaderSource);
    m_voxelProgram->addShaderFromSourceCode(QOpenGLShader::Fragment, voxelFragmentShaderSource);
    m_voxelProgram->link();
}

void PointCloudView::setupBackgroundBuffers()
{
    const char* vertexShaderSource = R"(
        #version 330 core
        layout(location = 0) in vec2 aPos;
        out float vPositionY;

        void main() {
            vPositionY = (aPos.y + 1.0) * 0.5;
            gl_Position = vec4(aPos, 0.0, 1.0);
        }
    )";

    const char* fragmentShaderSource = R"(
        #version 330 core
        in float vPositionY;
        uniform vec3 uTopColor;
        uniform vec3 uBottomColor;
        out vec4 FragColor;

        void main() {
            FragColor = vec4(mix(uBottomColor, uTopColor, vPositionY), 1.0);
        }
    )";

    m_backgroundProgram = new QOpenGLShaderProgram();
    m_backgroundProgram->addShaderFromSourceCode(QOpenGLShader::Vertex, vertexShaderSource);
    m_backgroundProgram->addShaderFromSourceCode(QOpenGLShader::Fragment, fragmentShaderSource);
    m_backgroundProgram->link();

    const float vertices[] = {
        -1.0f, -1.0f,
         1.0f, -1.0f,
        -1.0f,  1.0f,
         1.0f,  1.0f
    };

    m_backgroundVao.create();
    m_backgroundVao.bind();
    m_backgroundVbo.create();
    m_backgroundVbo.bind();
    m_backgroundVbo.setUsagePattern(QOpenGLBuffer::StaticDraw);
    m_backgroundVbo.allocate(vertices, int(sizeof(vertices)));
    m_backgroundProgram->enableAttributeArray(0);
    m_backgroundProgram->setAttributeBuffer(0, GL_FLOAT, 0, 2, 2 * int(sizeof(float)));
    m_backgroundVao.release();
}

void PointCloudView::setupBuffers()
{
    m_vao.create();
    m_vao.bind();
    
    m_vbo.create();
    m_vbo.bind();
    m_vbo.setUsagePattern(QOpenGLBuffer::DynamicDraw);
    m_pointCloudBufferCapacityBytes = qsizetype(1000) * qsizetype(sizeof(PointCloudPoint));
    m_vbo.allocate(static_cast<int>(m_pointCloudBufferCapacityBytes)); // 初始分配空间
    
    // 设置顶点属性
    m_program->enableAttributeArray(0);
    m_program->setAttributeBuffer(0, GL_FLOAT, offsetof(PointCloudPoint, x), 3, sizeof(PointCloudPoint));
    
    m_program->enableAttributeArray(1);
    m_program->setAttributeBuffer(1, GL_FLOAT, offsetof(PointCloudPoint, r), 3, sizeof(PointCloudPoint));
    
    m_vao.release();
}

//坐标轴属性
void PointCloudView::setupAxesBuffers()
{
    struct AxisVertex { float x, y, z, r, g, b; };
    std::vector<AxisVertex> lineVertices;
    std::vector<AxisVertex> triangleVertices;

    const float axisLen = 1.0f;
    const QVector3D colX(1.0f, 0.0f, 0.0f);
    const QVector3D colY(0.0f, 1.0f, 0.0f);
    const QVector3D colZ(0.0f, 0.0f, 1.0f);

    const auto addVertex = [](std::vector<AxisVertex>& vertices,
                              const QVector3D& point,
                              const QVector3D& color) {
        vertices.push_back({point.x(), point.y(), point.z(), color.x(), color.y(), color.z()});
    };
    const auto addLine = [&lineVertices, &addVertex](const QVector3D& p1,
                                                     const QVector3D& p2,
                                                     const QVector3D& color) {
        addVertex(lineVertices, p1, color);
        addVertex(lineVertices, p2, color);
    };

    const float coneHeight = 0.2f;
    const float coneBasePos = axisLen - coneHeight;
    addLine(QVector3D(0,0,0), QVector3D(coneBasePos, 0, 0), colX);
    addLine(QVector3D(0,0,0), QVector3D(0, coneBasePos, 0), colY);
    addLine(QVector3D(0,0,0), QVector3D(0, 0, coneBasePos), colZ);

    const float coneRadius = 0.08f;
    constexpr int coneSegments = 24;
    const auto addCone = [&triangleVertices, &addVertex, coneHeight, coneRadius](
                             const QVector3D& tip,
                             const QVector3D& axis,
                             const QVector3D& color) {
        QVector3D u = QVector3D::crossProduct(axis, QVector3D(0.0f, 0.0f, 1.0f));
        if (u.lengthSquared() < 1e-5f) {
            u = QVector3D::crossProduct(axis, QVector3D(0.0f, 1.0f, 0.0f));
        }
        u.normalize();
        const QVector3D v = QVector3D::crossProduct(axis, u).normalized();
        const QVector3D baseCenter = tip - axis * coneHeight;
        std::vector<QVector3D> base;
        base.reserve(coneSegments);
        for (int i = 0; i < coneSegments; ++i) {
            const float angle = 2.0f * float(M_PI) * float(i) / float(coneSegments);
            base.push_back(baseCenter + (u * std::cos(angle) + v * std::sin(angle)) * coneRadius);
        }

        for (int i = 0; i < coneSegments; ++i) {
            const QVector3D& a = base[i];
            const QVector3D& b = base[(i + 1) % coneSegments];
            const float shade = 0.72f + 0.28f * std::abs(std::cos(2.0f * float(M_PI) * float(i) / float(coneSegments)));
            const QVector3D sideColor = color * shade;
            addVertex(triangleVertices, tip, sideColor);
            addVertex(triangleVertices, a, sideColor);
            addVertex(triangleVertices, b, sideColor);
        }

        const QVector3D baseColor = color * 0.65f;
        for (int i = 0; i < coneSegments; ++i) {
            addVertex(triangleVertices, baseCenter, baseColor);
            addVertex(triangleVertices, base[(i + 1) % coneSegments], baseColor);
            addVertex(triangleVertices, base[i], baseColor);
        }
    };
    addCone(QVector3D(axisLen, 0.0f, 0.0f), QVector3D(1.0f, 0.0f, 0.0f), colX);
    addCone(QVector3D(0.0f, axisLen, 0.0f), QVector3D(0.0f, 1.0f, 0.0f), colY);
    addCone(QVector3D(0.0f, 0.0f, axisLen), QVector3D(0.0f, 0.0f, 1.0f), colZ);

    std::vector<AxisVertex> vertices;
    vertices.reserve(lineVertices.size() + triangleVertices.size());
    vertices.insert(vertices.end(), lineVertices.begin(), lineVertices.end());
    vertices.insert(vertices.end(), triangleVertices.begin(), triangleVertices.end());

    // 创建 VBO/VAO
    m_axesVao.create();
    m_axesVao.bind();

    m_axesVbo.create();
    m_axesVbo.bind();
    m_axesVbo.setUsagePattern(QOpenGLBuffer::StaticDraw);
    m_axesVbo.allocate(vertices.data(), int(vertices.size() * sizeof(AxisVertex)));

    m_program->enableAttributeArray(0);
    m_program->setAttributeBuffer(0, GL_FLOAT, 0, 3, sizeof(AxisVertex));
    m_program->enableAttributeArray(1);
    m_program->setAttributeBuffer(1, GL_FLOAT, 3 * sizeof(float), 3, sizeof(AxisVertex));

    m_axesVao.release();
    m_axesVbo.release();

    m_axesLineVertexCount = int(lineVertices.size());
    m_axesTriangleVertexCount = int(triangleVertices.size());
}

void PointCloudView::setupCrossSectionBuffers()
{
    m_crossSectionVao.create();
    m_crossSectionVao.bind();

    m_crossSectionVbo.create();
    m_crossSectionVbo.bind();
    m_crossSectionVbo.setUsagePattern(QOpenGLBuffer::DynamicDraw);
    m_crossSectionVbo.allocate(1);

    m_program->enableAttributeArray(0);
    m_program->setAttributeBuffer(0, GL_FLOAT, offsetof(PointCloudCrossSection::ColoredVertex, x), 3, sizeof(PointCloudCrossSection::ColoredVertex));
    m_program->enableAttributeArray(1);
    m_program->setAttributeBuffer(1, GL_FLOAT, offsetof(PointCloudCrossSection::ColoredVertex, r), 3, sizeof(PointCloudCrossSection::ColoredVertex));

    m_crossSectionVao.release();
    m_crossSectionVbo.release();

    m_crossSectionTriangleVao.create();
    m_crossSectionTriangleVao.bind();

    m_crossSectionTriangleVbo.create();
    m_crossSectionTriangleVbo.bind();
    m_crossSectionTriangleVbo.setUsagePattern(QOpenGLBuffer::DynamicDraw);
    m_crossSectionTriangleVbo.allocate(1);

    m_program->enableAttributeArray(0);
    m_program->setAttributeBuffer(0, GL_FLOAT, offsetof(PointCloudCrossSection::ColoredVertex, x), 3, sizeof(PointCloudCrossSection::ColoredVertex));
    m_program->enableAttributeArray(1);
    m_program->setAttributeBuffer(1, GL_FLOAT, offsetof(PointCloudCrossSection::ColoredVertex, r), 3, sizeof(PointCloudCrossSection::ColoredVertex));

    m_crossSectionTriangleVao.release();
    m_crossSectionTriangleVbo.release();
}

void PointCloudView::setupFreeDomVoxelBuffers()
{
    const VoxelCubeVertex vertices[] = {
        {-0.5f,-0.5f,-0.5f, 0.0f, 0.0f,-1.0f}, { 0.5f, 0.5f,-0.5f, 0.0f, 0.0f,-1.0f}, { 0.5f,-0.5f,-0.5f, 0.0f, 0.0f,-1.0f},
        {-0.5f,-0.5f,-0.5f, 0.0f, 0.0f,-1.0f}, {-0.5f, 0.5f,-0.5f, 0.0f, 0.0f,-1.0f}, { 0.5f, 0.5f,-0.5f, 0.0f, 0.0f,-1.0f},
        {-0.5f,-0.5f, 0.5f, 0.0f, 0.0f, 1.0f}, { 0.5f,-0.5f, 0.5f, 0.0f, 0.0f, 1.0f}, { 0.5f, 0.5f, 0.5f, 0.0f, 0.0f, 1.0f},
        {-0.5f,-0.5f, 0.5f, 0.0f, 0.0f, 1.0f}, { 0.5f, 0.5f, 0.5f, 0.0f, 0.0f, 1.0f}, {-0.5f, 0.5f, 0.5f, 0.0f, 0.0f, 1.0f},
        {-0.5f,-0.5f,-0.5f,-1.0f, 0.0f, 0.0f}, {-0.5f,-0.5f, 0.5f,-1.0f, 0.0f, 0.0f}, {-0.5f, 0.5f, 0.5f,-1.0f, 0.0f, 0.0f},
        {-0.5f,-0.5f,-0.5f,-1.0f, 0.0f, 0.0f}, {-0.5f, 0.5f, 0.5f,-1.0f, 0.0f, 0.0f}, {-0.5f, 0.5f,-0.5f,-1.0f, 0.0f, 0.0f},
        { 0.5f,-0.5f,-0.5f, 1.0f, 0.0f, 0.0f}, { 0.5f, 0.5f, 0.5f, 1.0f, 0.0f, 0.0f}, { 0.5f,-0.5f, 0.5f, 1.0f, 0.0f, 0.0f},
        { 0.5f,-0.5f,-0.5f, 1.0f, 0.0f, 0.0f}, { 0.5f, 0.5f,-0.5f, 1.0f, 0.0f, 0.0f}, { 0.5f, 0.5f, 0.5f, 1.0f, 0.0f, 0.0f},
        {-0.5f,-0.5f,-0.5f, 0.0f,-1.0f, 0.0f}, { 0.5f,-0.5f,-0.5f, 0.0f,-1.0f, 0.0f}, { 0.5f,-0.5f, 0.5f, 0.0f,-1.0f, 0.0f},
        {-0.5f,-0.5f,-0.5f, 0.0f,-1.0f, 0.0f}, { 0.5f,-0.5f, 0.5f, 0.0f,-1.0f, 0.0f}, {-0.5f,-0.5f, 0.5f, 0.0f,-1.0f, 0.0f},
        {-0.5f, 0.5f,-0.5f, 0.0f, 1.0f, 0.0f}, {-0.5f, 0.5f, 0.5f, 0.0f, 1.0f, 0.0f}, { 0.5f, 0.5f, 0.5f, 0.0f, 1.0f, 0.0f},
        {-0.5f, 0.5f,-0.5f, 0.0f, 1.0f, 0.0f}, { 0.5f, 0.5f, 0.5f, 0.0f, 1.0f, 0.0f}, { 0.5f, 0.5f,-0.5f, 0.0f, 1.0f, 0.0f}
    };
    m_freeDomVoxelCubeVbo.create();
    m_freeDomVoxelCubeVbo.bind();
    m_freeDomVoxelCubeVbo.setUsagePattern(QOpenGLBuffer::StaticDraw);
    m_freeDomVoxelCubeVbo.allocate(vertices, int(sizeof(vertices)));
    m_freeDomVoxelCubeVbo.release();
    m_freeDomVoxelCubeVertexCount = int(sizeof(vertices) / sizeof(vertices[0]));
}

void PointCloudView::uploadFreeDomVoxelInstances(
    const QVector<SlamRenderVertex>& instances,
    QOpenGLBuffer& instanceVbo,
    QOpenGLVertexArrayObject& vao,
    qsizetype& capacityBytes,
    int& instanceCount)
{
    instanceCount = instances.size();
    if (!vao.isCreated()) {
        vao.create();
    }
    vao.bind();
    m_freeDomVoxelCubeVbo.bind();
    m_voxelProgram->enableAttributeArray(0);
    m_voxelProgram->setAttributeBuffer(0, GL_FLOAT, offsetof(VoxelCubeVertex, x), 3, sizeof(VoxelCubeVertex));
    m_voxelProgram->enableAttributeArray(1);
    m_voxelProgram->setAttributeBuffer(1, GL_FLOAT, offsetof(VoxelCubeVertex, nx), 3, sizeof(VoxelCubeVertex));

    if (!instanceVbo.isCreated()) {
        instanceVbo.create();
        instanceVbo.setUsagePattern(QOpenGLBuffer::DynamicDraw);
    }
    instanceVbo.bind();
    const qsizetype byteCount = instances.size() * qsizetype(sizeof(SlamRenderVertex));
    if (byteCount > capacityBytes) {
        instanceVbo.allocate(instances.constData(), static_cast<int>(byteCount));
        capacityBytes = byteCount;
    } else if (byteCount > 0) {
        instanceVbo.write(0, instances.constData(), static_cast<int>(byteCount));
    }
    m_voxelProgram->enableAttributeArray(3);
    m_voxelProgram->setAttributeBuffer(3, GL_FLOAT, offsetof(SlamRenderVertex, x), 3, sizeof(SlamRenderVertex));
    glVertexAttribDivisor(3, 1);
    m_voxelProgram->enableAttributeArray(4);
    m_voxelProgram->setAttributeBuffer(4, GL_FLOAT, offsetof(SlamRenderVertex, r), 3, sizeof(SlamRenderVertex));
    glVertexAttribDivisor(4, 1);
    instanceVbo.release();
    m_freeDomVoxelCubeVbo.release();
    vao.release();
}

void PointCloudView::uploadSlamRenderOverlayIfNeeded()
{
    if ((!m_slamRenderUploadPending && !m_slamPoseAxisUploadPending) ||
        !m_program || QOpenGLContext::currentContext() != context()) {
        return;
    }

    if (!m_slamRenderUploadPending) {
        uploadSlamRenderBuffer(this,
                               m_program,
                               m_slamRenderSnapshot.poseAxisVertices,
                               m_slamPoseAxisVbo,
                               m_slamPoseAxisVao,
                               m_slamPoseAxisBufferCapacityBytes,
                               m_slamPoseAxisVertexCount);
        m_slamPoseAxisUploadPending = false;
        return;
    }

    const bool crossSectionEnabled =
        m_crossSectionState.enabled && m_crossSectionState.initialized;
    QVector<SlamRenderVertex> clippedWorldFrameVertices;
    QVector<SlamRenderVertex> clippedDynamicObjectVertices;
    QVector<SlamRenderVertex> clippedFreeDomDynamicPointsVertices;
    QVector<SlamRenderVertex> combinedFreeDomDynamicPointsVertices =
        m_slamRenderSnapshot.dynamicAggressiveVertices;
    combinedFreeDomDynamicPointsVertices += m_slamRenderSnapshot.dynamicModerateVertices;
    combinedFreeDomDynamicPointsVertices += m_slamRenderSnapshot.dynamicConservativeVertices;
    const QVector<SlamRenderVertex>* worldFrameVertices =
        &m_slamRenderSnapshot.worldFrameVertices;
    const QVector<SlamRenderVertex>* dynamicObjectVertices =
        &m_slamRenderSnapshot.dynamicObjectVertices;
    const QVector<SlamRenderVertex>* freeDomDynamicPointsVertices =
        &combinedFreeDomDynamicPointsVertices;
    if (crossSectionEnabled) {
        clippedWorldFrameVertices = clipSlamRenderVertices(
            m_slamRenderSnapshot.worldFrameVertices,
            m_crossSectionState);
        clippedDynamicObjectVertices = clipSlamRenderVertices(
            m_slamRenderSnapshot.dynamicObjectVertices,
            m_crossSectionState);
        clippedFreeDomDynamicPointsVertices = clipSlamRenderVertices(
            combinedFreeDomDynamicPointsVertices,
            m_crossSectionState);
        worldFrameVertices = &clippedWorldFrameVertices;
        dynamicObjectVertices = &clippedDynamicObjectVertices;
        freeDomDynamicPointsVertices = &clippedFreeDomDynamicPointsVertices;
    }

    uploadSlamRenderBuffer(this,
                           m_program,
                           m_slamRenderSnapshot.trajectoryVertices,
                           m_slamTrajectoryVbo,
                           m_slamTrajectoryVao,
                           m_slamTrajectoryBufferCapacityBytes,
                           m_slamTrajectoryVertexCount);
    uploadSlamRenderBuffer(this,
                           m_program,
                           m_slamRenderSnapshot.loopClosureVertices,
                           m_slamLoopClosureVbo,
                           m_slamLoopClosureVao,
                           m_slamLoopClosureBufferCapacityBytes,
                           m_slamLoopClosureVertexCount);
    uploadSlamRenderBuffer(this,
                           m_program,
                           m_slamRenderSnapshot.poseAxisVertices,
                           m_slamPoseAxisVbo,
                           m_slamPoseAxisVao,
                           m_slamPoseAxisBufferCapacityBytes,
                           m_slamPoseAxisVertexCount);
    uploadSlamRenderBuffer(this,
                           m_program,
                           *worldFrameVertices,
                           m_slamWorldFrameVbo,
                           m_slamWorldFrameVao,
                           m_slamWorldFrameBufferCapacityBytes,
                           m_slamWorldFrameVertexCount);
    uploadSlamRenderBuffer(this,
                           m_program,
                           m_slamRenderSnapshot.bodyFrameVertices,
                           m_slamBodyFrameVbo,
                           m_slamBodyFrameVao,
                           m_slamBodyFrameBufferCapacityBytes,
                           m_slamBodyFrameVertexCount);
    uploadSlamRenderBuffer(this,
                           m_program,
                           *dynamicObjectVertices,
                           m_slamDynamicObjectVbo,
                           m_slamDynamicObjectVao,
                           m_slamDynamicObjectBufferCapacityBytes,
                           m_slamDynamicObjectVertexCount);
    uploadSlamRenderBuffer(this,
                           m_program,
                           *freeDomDynamicPointsVertices,
                           m_slamFreeDomDynamicPointsVbo,
                           m_slamFreeDomDynamicPointsVao,
                           m_slamFreeDomDynamicPointsBufferCapacityBytes,
                           m_slamFreeDomDynamicPointsVertexCount);
    auto freeDomLayerVertices = [this, crossSectionEnabled](
                                       const QVector<SlamRenderVertex>& vertices,
                                       QVector<SlamRenderVertex>& clippedVertices)
        -> const QVector<SlamRenderVertex>& {
        if (crossSectionEnabled) {
            clippedVertices = clipSlamRenderVertices(vertices, m_crossSectionState);
            return clippedVertices;
        }
        return vertices;
    };
    QVector<SlamRenderVertex> clippedEnhancedPoints;
    auto uploadVoxelLayerIfNeeded = [this, crossSectionEnabled](
        const QVector<SlamRenderVertex>& vertices,
        quint64 revision,
        quint64& uploadedRevision,
        QOpenGLBuffer& vbo,
        QOpenGLVertexArrayObject& vao,
        qsizetype& capacityBytes,
        int& instanceCount) {
        if (!m_slamVoxelClipUploadPending && uploadedRevision == revision)
            return;
        QVector<SlamRenderVertex> clippedVertices;
        const QVector<SlamRenderVertex>* uploadVertices = &vertices;
        if (crossSectionEnabled) {
            clippedVertices = clipSlamRenderVertices(vertices, m_crossSectionState);
            uploadVertices = &clippedVertices;
        }
        uploadFreeDomVoxelInstances(*uploadVertices, vbo, vao, capacityBytes, instanceCount);
        uploadedRevision = revision;
    };
    uploadVoxelLayerIfNeeded(
        m_slamRenderSnapshot.freeDomScanVoxelVertices,
        m_slamRenderSnapshot.freeDomScanVoxelRevision,
        m_uploadedFreeDomScanVoxelRevision,
        m_slamFreeDomScanVoxelVbo, m_slamFreeDomScanVoxelVao,
        m_slamFreeDomScanVoxelBufferCapacityBytes, m_slamFreeDomScanVoxelVertexCount);
    uploadVoxelLayerIfNeeded(
        m_slamRenderSnapshot.freeDomDynamicVoxelVertices,
        m_slamRenderSnapshot.freeDomDynamicVoxelRevision,
        m_uploadedFreeDomDynamicVoxelRevision,
        m_slamFreeDomDynamicVoxelVbo, m_slamFreeDomDynamicVoxelVao,
        m_slamFreeDomDynamicVoxelBufferCapacityBytes, m_slamFreeDomDynamicVoxelVertexCount);
    uploadVoxelLayerIfNeeded(
        m_slamRenderSnapshot.freeDomRaycastedVoxelVertices,
        m_slamRenderSnapshot.freeDomRaycastedVoxelRevision,
        m_uploadedFreeDomRaycastedVoxelRevision,
        m_slamFreeDomRaycastedVoxelVbo, m_slamFreeDomRaycastedVoxelVao,
        m_slamFreeDomRaycastedVoxelBufferCapacityBytes, m_slamFreeDomRaycastedVoxelVertexCount);
    uploadVoxelLayerIfNeeded(
        m_slamRenderSnapshot.freeDomFreeVoxelVertices,
        m_slamRenderSnapshot.freeDomFreeVoxelRevision,
        m_uploadedFreeDomFreeVoxelRevision,
        m_slamFreeDomFreeVoxelVbo, m_slamFreeDomFreeVoxelVao,
        m_slamFreeDomFreeVoxelBufferCapacityBytes, m_slamFreeDomFreeVoxelVertexCount);
    uploadVoxelLayerIfNeeded(
        m_slamRenderSnapshot.freeDomStaticVoxelVertices,
        m_slamRenderSnapshot.freeDomStaticVoxelRevision,
        m_uploadedFreeDomStaticVoxelRevision,
        m_slamFreeDomStaticVoxelVbo, m_slamFreeDomStaticVoxelVao,
        m_slamFreeDomStaticVoxelBufferCapacityBytes, m_slamFreeDomStaticVoxelVertexCount);
    const QVector<SlamRenderVertex>& enhancedPoints = freeDomLayerVertices(
        m_slamRenderSnapshot.freeDomEnhancedVertices, clippedEnhancedPoints);
    uploadSlamRenderBuffer(this, m_program, enhancedPoints,
                           m_slamFreeDomEnhancedVbo, m_slamFreeDomEnhancedVao,
                           m_slamFreeDomEnhancedBufferCapacityBytes,
                           m_slamFreeDomEnhancedVertexCount);
    m_slamRenderUploadPending = false;
    m_slamPoseAxisUploadPending = false;
    m_slamVoxelClipUploadPending = false;
}

void PointCloudView::destroySlamRenderOverlay()
{
    m_slamWorldFrameVbo.destroy();
    m_slamWorldFrameVao.destroy();
    m_slamBodyFrameVbo.destroy();
    m_slamBodyFrameVao.destroy();
    m_slamDynamicObjectVbo.destroy();
    m_slamDynamicObjectVao.destroy();
    m_slamFreeDomDynamicPointsVbo.destroy();
    m_slamFreeDomDynamicPointsVao.destroy();
    m_slamFreeDomScanVoxelVbo.destroy();
    m_slamFreeDomScanVoxelVao.destroy();
    m_slamFreeDomDynamicVoxelVbo.destroy();
    m_slamFreeDomDynamicVoxelVao.destroy();
    m_slamFreeDomRaycastedVoxelVbo.destroy();
    m_slamFreeDomRaycastedVoxelVao.destroy();
    m_slamFreeDomFreeVoxelVbo.destroy();
    m_slamFreeDomFreeVoxelVao.destroy();
    m_slamFreeDomStaticVoxelVbo.destroy();
    m_slamFreeDomStaticVoxelVao.destroy();
    m_slamFreeDomEnhancedVbo.destroy();
    m_slamFreeDomEnhancedVao.destroy();
    m_slamPoseAxisVbo.destroy();
    m_slamPoseAxisVao.destroy();
    m_slamTrajectoryVbo.destroy();
    m_slamTrajectoryVao.destroy();
    m_slamLoopClosureVbo.destroy();
    m_slamLoopClosureVao.destroy();
    m_slamTrajectoryBufferCapacityBytes = 0;
    m_slamLoopClosureBufferCapacityBytes = 0;
    m_slamPoseAxisBufferCapacityBytes = 0;
    m_slamWorldFrameBufferCapacityBytes = 0;
    m_slamBodyFrameBufferCapacityBytes = 0;
    m_slamDynamicObjectBufferCapacityBytes = 0;
    m_slamFreeDomDynamicPointsBufferCapacityBytes = 0;
    m_slamFreeDomScanVoxelBufferCapacityBytes = 0;
    m_slamFreeDomDynamicVoxelBufferCapacityBytes = 0;
    m_slamFreeDomRaycastedVoxelBufferCapacityBytes = 0;
    m_slamFreeDomFreeVoxelBufferCapacityBytes = 0;
    m_slamFreeDomStaticVoxelBufferCapacityBytes = 0;
    m_slamFreeDomEnhancedBufferCapacityBytes = 0;
    m_slamTrajectoryVertexCount = 0;
    m_slamLoopClosureVertexCount = 0;
    m_slamPoseAxisVertexCount = 0;
    m_slamWorldFrameVertexCount = 0;
    m_slamBodyFrameVertexCount = 0;
    m_slamDynamicObjectVertexCount = 0;
    m_slamFreeDomDynamicPointsVertexCount = 0;
    m_slamFreeDomScanVoxelVertexCount = 0;
    m_slamFreeDomDynamicVoxelVertexCount = 0;
    m_slamFreeDomRaycastedVoxelVertexCount = 0;
    m_slamFreeDomFreeVoxelVertexCount = 0;
    m_slamFreeDomStaticVoxelVertexCount = 0;
    m_slamFreeDomEnhancedVertexCount = 0;
    m_uploadedFreeDomScanVoxelRevision = std::numeric_limits<quint64>::max();
    m_uploadedFreeDomDynamicVoxelRevision = std::numeric_limits<quint64>::max();
    m_uploadedFreeDomRaycastedVoxelRevision = std::numeric_limits<quint64>::max();
    m_uploadedFreeDomFreeVoxelRevision = std::numeric_limits<quint64>::max();
    m_uploadedFreeDomStaticVoxelRevision = std::numeric_limits<quint64>::max();
}

void PointCloudView::setupStlModelBuffers()
{
    m_stlModelVao.create();
    m_stlModelVao.bind();

    m_stlModelVbo.create();
    m_stlModelVbo.bind();
    m_stlModelVbo.setUsagePattern(QOpenGLBuffer::DynamicDraw);
    m_stlModelVbo.allocate(1);

    m_program->enableAttributeArray(0);
    m_program->setAttributeBuffer(0, GL_FLOAT, offsetof(StlRenderVertex, x), 3, sizeof(StlRenderVertex));
    m_program->enableAttributeArray(1);
    m_program->setAttributeBuffer(1, GL_FLOAT, offsetof(StlRenderVertex, r), 3, sizeof(StlRenderVertex));
    m_program->enableAttributeArray(2);
    m_program->setAttributeBuffer(2, GL_FLOAT, offsetof(StlRenderVertex, nx), 3, sizeof(StlRenderVertex));

    m_stlModelVao.release();
    m_stlModelVbo.release();
}

void PointCloudView::setGridVisible(bool visible)
{
    if (m_gridVisible != visible) {
        m_gridVisible = visible;
        update(); // 触发重绘
    }
}

void PointCloudView::setGridConfig(const GridConfig& config)
{
    GridConfig normalized = config;
    normalized.range = std::max(1.0f, normalized.range);
    normalized.step = std::max(0.1f, normalized.step);
    if (!normalized.color.isValid()) {
        normalized.color = QColor(77, 77, 77);
    }
    if (normalized.type != GridConfig::Square &&
        normalized.type != GridConfig::ConcentricCircles &&
        normalized.type != GridConfig::SquareAndConcentricCircles) {
        normalized.type = GridConfig::Square;
    }

    m_gridConfig = normalized;
    m_gridZoomDistance = -1.0f;
    const float oldDistance = m_distance;
    m_distance = std::clamp(m_distance, 0.1f, maximumCameraDistance());
    if (m_projectionMode == ProjectionMode::Flight) {
        m_viewerPosition += cameraForward() * (oldDistance - m_distance);
    }
    m_slamFollowDistanceM = std::clamp(m_slamFollowDistanceM,
                                      kSlamFollowMinDistanceM, maximumCameraDistance());
    update();
}

void PointCloudView::setupGridBuffers()
{
    const char* vertexSource = R"(
        #version 330 core
        uniform mat4 uViewProjection;
        out vec2 vNdc;
        flat out vec3 vXAxisLine;
        flat out vec3 vYAxisLine;
        void main() {
            vec2 position = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));
            vNdc = position * 2.0 - 1.0;
            gl_Position = vec4(vNdc, 0.0, 1.0);
            vec3 origin = uViewProjection[3].xyw;
            vXAxisLine = cross(origin, uViewProjection[0].xyw);
            vYAxisLine = cross(origin, uViewProjection[1].xyw);
        }
    )";
    const char* fragmentSource = R"(
        #version 330 core
        in vec2 vNdc;
        flat in vec3 vXAxisLine;
        flat in vec3 vYAxisLine;
        out vec4 FragColor;
        uniform mat4 uInverseViewProjection;
        uniform mat4 uViewProjection;
        uniform mat4 uView;
        uniform vec3 uColor;
        uniform float uRange;
        uniform float uMinorStep;
        uniform float uMajorStep;
        uniform float uOuterStep;
        uniform float uLevelBlend;
        uniform float uFadeStep;
        uniform float uPixelRatio;
        uniform vec2 uViewportSize;
        uniform float uDensityScale;
        uniform vec2 uDensityFade;
        uniform float uRangeFadeStart;
        uniform int uType;
        uniform int uPerspective;
        uniform int uUseSceneDepth;
        uniform sampler2D uSceneDepth;

        // Derivative-based coverage keeps lines near one logical pixel wide.
        float lineCoverage(float distanceToLine, float footprint) {
            return 1.0 - smoothstep(0.0, uPixelRatio, distanceToLine / footprint);
        }
        float axisCoverage(vec3 line) {
            // Ground-coordinate derivatives jump across the horizon; use the projected axis instead.
            float footprint = length(2.0 * line.xy / uViewportSize);
            if (footprint == 0.0) return 0.0; // An axis viewed end-on projects to a point.
            return lineCoverage(abs(dot(line, vec3(vNdc, 1.0))), footprint);
        }
        float periodicLine(float coordinate, float spacing, float footprint) {
            float distanceToLine = abs(fract(coordinate / spacing + 0.5) - 0.5) * spacing;
            return lineCoverage(distanceToLine, footprint);
        }
        float densityFade(float footprint, float spacing) {
            return 1.0 - smoothstep(uDensityFade.x, uDensityFade.y, footprint / spacing);
        }
        float squareGrid(vec2 p, vec2 footprint, float spacing) {
            return max(periodicLine(p.x, spacing, footprint.x),
                       periodicLine(p.y, spacing, footprint.y));
        }
        float gridLayer(vec2 p, vec2 footprint, float radius, float radialFootprint,
                        float spacing) {
            float square = 0.0;
            float rings = 0.0;
            if (uType != 1) {
                square = squareGrid(p, footprint, spacing);
            }
            if (uType != 0) {
                // No zero-radius ring: the axes mark the world origin.
                rings = periodicLine(radius, spacing, radialFootprint)
                    * smoothstep(0.0, spacing * 0.5, radius);
                if (uType == 2) rings *= 0.55;
            }
            return max(square, rings);
        }
        void main() {
            vec4 nearH = uInverseViewProjection * vec4(vNdc, -1.0, 1.0);
            vec4 farH = uInverseViewProjection * vec4(vNdc, 1.0, 1.0);
            vec3 nearPoint = nearH.xyz / nearH.w;
            vec3 ray = farH.xyz / farH.w - nearPoint;
            if (abs(ray.z) < 0.000001) discard;
            float t = -nearPoint.z / ray.z;
            if (t <= 0.0 || t >= 1.0) discard;
            vec3 world = nearPoint + ray * t;
            vec4 clip = uViewProjection * vec4(world, 1.0);
            float depth = clip.z / clip.w * 0.5 + 0.5;
            gl_FragDepth = depth;
            vec2 p = world.xy;
            vec2 footprint = max(fwidth(p), vec2(0.000001));
            float radius = length(p);
            float radialFootprint = max(fwidth(radius), 0.000001);
            if (uUseSceneDepth == 1 && depth >= texture(uSceneDepth, vNdc * 0.5 + 0.5).r)
                discard;
            float viewDepth = -(uView * vec4(world, 1.0)).z;
            // One density footprint per depth slice, shared by both grid directions.
            // This avoids wedge-shaped cutoffs from independent X/Y derivatives.
            float densityFootprint = uDensityScale
                * (uPerspective == 1 ? viewDepth * viewDepth : 1.0);
            float squareDistance = max(abs(p.x), abs(p.y));
            // All layers share one fade, including during a spacing transition.
            float rangeDistance = uType == 0 ? squareDistance : radius;
            float rangeFade = 1.0 - smoothstep(uRange * uRangeFadeStart, uRange, rangeDistance);
            float gridVisibility = densityFade(densityFootprint, uFadeStep) * rangeFade;
            // All three intervals divide into each other. Coarsening removes existing lines
            // and promotes shared ones instead of overlaying two incompatible lattices.
            float coverage = max(
                0.36 * (1.0 - uLevelBlend) * gridLayer(p, footprint, radius, radialFootprint, uMinorStep),
                mix(0.86, 0.36, uLevelBlend) * gridLayer(p, footprint, radius, radialFootprint, uMajorStep));
            if (uLevelBlend > 0.0) {
                coverage = max(coverage, 0.86 * uLevelBlend
                    * gridLayer(p, footprint, radius, radialFootprint, uOuterStep));
            }
            float alpha = coverage;
            float xAxis = axisCoverage(vXAxisLine) * 0.92;
            float yAxis = axisCoverage(vYAxisLine) * 0.92;
            vec3 color = uColor;
            float axisAlpha = max(xAxis, yAxis);
            if (axisAlpha > 0.0) {
                vec3 axisColor = xAxis >= yAxis ? vec3(0.95, 0.18, 0.15) : vec3(0.12, 0.82, 0.24);
                float combined = axisAlpha + alpha * (1.0 - axisAlpha);
                color = (axisColor * axisAlpha + color * alpha * (1.0 - axisAlpha)) / combined;
                alpha = combined;
            }
            alpha *= gridVisibility;
            if (alpha <= 0.001) discard;
            FragColor = vec4(color, alpha);
        }
    )";
    m_gridProgram = new QOpenGLShaderProgram();
    m_gridProgram->addShaderFromSourceCode(QOpenGLShader::Vertex, vertexSource);
    m_gridProgram->addShaderFromSourceCode(QOpenGLShader::Fragment, fragmentSource);
    m_gridProgram->link();
    m_gridVao.create();
}

void PointCloudView::drawGrid(bool edlActive)
{
    const bool perspective = m_projectionMode != ProjectionMode::Orthographic;
    const QMatrix4x4 inverseView = m_modelView.inverted();
    const QVector3D eye = inverseView.map(QVector3D());
    const QVector3D forward = inverseView.mapVector(QVector3D(0.0f, 0.0f, -1.0f));
    const float range = m_gridConfig.range;
    const float zoomDistance = m_projectionMode == ProjectionMode::SlamPoseFollow
        ? m_slamFollowDistanceM : m_distance;
    const QMatrix4x4 viewProjection = m_projection * m_modelView;
    const QMatrix4x4 inverseViewProjection = viewProjection.inverted();
    if (zoomDistance != m_gridZoomDistance) {
        // Refresh the density reference only on zoom. Rotating or panning alone keeps the levels.
        m_gridZoomDistance = zoomDistance;
        m_gridZoomDepth = zoomDistance;
        if (perspective && m_gridConfig.autoSpacing) {
            // The observer can look away from its pivot. Sample the visible ground instead of
            // treating the camera's virtual orbit distance as the depth of the displayed grid.
            float weightedLogDepth = 0.0f;
            float totalWeight = 0.0f;
            for (int y = -2; y <= 2; ++y) {
                for (int x = -2; x <= 2; ++x) {
                    const QVector3D nearPoint = (inverseViewProjection
                        * QVector4D(x * 0.375f, y * 0.375f, -1.0f, 1.0f)).toVector3DAffine();
                    const QVector3D farPoint = (inverseViewProjection
                        * QVector4D(x * 0.375f, y * 0.375f, 1.0f, 1.0f)).toVector3DAffine();
                    const QVector3D ray = farPoint - nearPoint;
                    if (std::abs(ray.z()) < 0.000001f) continue;
                    const float t = -nearPoint.z() / ray.z();
                    if (t <= 0.0f || t >= 1.0f) continue;
                    const QVector3D ground = nearPoint + ray * t;
                    const float rangeDistance = m_gridConfig.type == GridConfig::Square
                        ? std::max(std::abs(ground.x()), std::abs(ground.y()))
                        : QVector2D(ground.x(), ground.y()).length();
                    if (rangeDistance >= range) continue;
                    // Samples leave the range with zero weight, avoiding density jumps
                    // when a sample crosses the grid boundary during zoom.
                    const float weight = gridFade(rangeDistance, range * kGridRangeFadeStart, range)
                        * gridFade(t, 0.8f, 1.0f);
                    weightedLogDepth += std::log(-m_modelView.map(ground).z()) * weight;
                    totalWeight += weight;
                }
            }
            if (totalWeight > 0.0f) {
                m_gridZoomDepth = std::exp(weightedLogDepth / totalWeight);
            }
        }
    }
    const float viewSpan = perspective ? m_gridZoomDepth : 1.0f;
    const float metersPerPixel = 2.0f * viewSpan
        / (m_projection(1, 1) * float(qMax(1, height())));
    const float planeScale = perspective ? std::abs(eye.z()) : std::abs(forward.z());
    const float densityScale = 2.0f
        / (m_projection(1, 1) * float(qMax(1, height())) * std::max(0.000001f, planeScale));
    m_gridDensityScale = densityScale;
    m_gridMinorStep = m_gridFadeStep = m_gridConfig.step;
    m_gridMajorStep = m_gridOuterStep = m_gridConfig.step * 5.0f;
    m_gridLevelBlend = 0.0f;
    if (m_gridConfig.autoSpacing) {
        // Nested 1/5/10/50/... levels stay aligned throughout a zoom transition.
        // The configured base interval anchors the hierarchy and remains its lower bound.
        const float desiredStep = std::max(m_gridConfig.step, metersPerPixel * 48.0f);
        const float decade = m_gridConfig.step
            * std::pow(10.0f, std::floor(std::log10(desiredStep / m_gridConfig.step)));
        const float mantissa = desiredStep / decade;
        if (mantissa < 5.0f) {
            m_gridMinorStep = decade;
            m_gridMajorStep = decade * 5.0f;
            m_gridOuterStep = decade * 10.0f;
        } else {
            m_gridMinorStep = decade * 5.0f;
            m_gridMajorStep = decade * 10.0f;
            m_gridOuterStep = decade * 50.0f;
        }
        m_gridFadeStep = desiredStep;
        const float blend = std::log(desiredStep / m_gridMinorStep)
            / std::log(m_gridMajorStep / m_gridMinorStep);
        m_gridLevelBlend = blend * blend * (3.0f - 2.0f * blend);
    }
    // Reference numbers always use one uniform interval. A hysteresis band prevents
    // small zoom reversals from repeatedly adding and removing intermediate labels.
    if (m_gridLabelStep <= m_gridMajorStep) {
        m_gridLabelStep = m_gridLevelBlend > 0.6f ? m_gridOuterStep : m_gridMajorStep;
    } else {
        m_gridLabelStep = m_gridLevelBlend < 0.4f ? m_gridMajorStep : m_gridOuterStep;
    }

    m_gridProgram->bind();
    m_gridProgram->setUniformValue("uInverseViewProjection", inverseViewProjection);
    m_gridProgram->setUniformValue("uViewProjection", viewProjection);
    m_gridProgram->setUniformValue("uView", m_modelView);
    m_gridProgram->setUniformValue("uColor", QVector3D(m_gridConfig.color.redF(),
                                                     m_gridConfig.color.greenF(),
                                                     m_gridConfig.color.blueF()));
    m_gridProgram->setUniformValue("uRange", range);
    m_gridProgram->setUniformValue("uMinorStep", m_gridMinorStep);
    m_gridProgram->setUniformValue("uMajorStep", m_gridMajorStep);
    m_gridProgram->setUniformValue("uOuterStep", m_gridOuterStep);
    m_gridProgram->setUniformValue("uLevelBlend", m_gridLevelBlend);
    m_gridProgram->setUniformValue("uFadeStep", m_gridFadeStep);
    m_gridProgram->setUniformValue("uPixelRatio", float(devicePixelRatioF()));
    const QSize viewportSize = widgetPhysicalSize();
    m_gridProgram->setUniformValue("uViewportSize",
        QVector2D(float(viewportSize.width()), float(viewportSize.height())));
    m_gridProgram->setUniformValue("uDensityScale", densityScale);
    m_gridProgram->setUniformValue("uDensityFade",
        QVector2D(1.0f / kGridDensityFadeStartPx, 1.0f / kGridDensityFadeEndPx));
    m_gridProgram->setUniformValue("uRangeFadeStart", kGridRangeFadeStart);
    m_gridProgram->setUniformValue("uType", int(m_gridConfig.type));
    m_gridProgram->setUniformValue("uPerspective", perspective ? 1 : 0);
    m_gridProgram->setUniformValue("uUseSceneDepth", edlActive ? 1 : 0);
    m_gridProgram->setUniformValue("uSceneDepth", 0);
    glActiveTexture(GL_TEXTURE0);
    if (edlActive) {
        glDisable(GL_DEPTH_TEST);
        glBindTexture(GL_TEXTURE_2D, m_edlRenderer->sceneDepthTexture());
    } else {
        glEnable(GL_DEPTH_TEST);
    }
    glDepthMask(GL_FALSE);
    glEnable(GL_BLEND);
    glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
    m_gridVao.bind();
    glDrawArrays(GL_TRIANGLES, 0, 3);
    m_gridVao.release();
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
    glBindTexture(GL_TEXTURE_2D, 0);
    m_gridProgram->release();
}

static QMatrix4x4 quaternionToMatrix(const QQuaternion& q)
{
    QMatrix4x4 m;
    m.setToIdentity();
    const float x = q.x(), y = q.y(), z = q.z(), w = q.scalar();
    const float xx = x * x, yy = y * y, zz = z * z;
    const float xy = x * y, xz = x * z, yz = y * z;
    const float wx = w * x, wy = w * y, wz = w * z;

    m(0,0) = 1.0f - 2.0f * (yy + zz);
    m(0,1) = 2.0f * (xy - wz);
    m(0,2) = 2.0f * (xz + wy);

    m(1,0) = 2.0f * (xy + wz);
    m(1,1) = 1.0f - 2.0f * (xx + zz);
    m(1,2) = 2.0f * (yz - wx);

    m(2,0) = 2.0f * (xz - wy);
    m(2,1) = 2.0f * (yz + wx);
    m(2,2) = 1.0f - 2.0f * (xx + yy);
    return m;
}

QVector3D PointCloudView::mapToArcball(const QPoint& p) const
{
    float x = (2.0f * p.x() - width()) / qMax(1, width());
    float y = (height() - 2.0f * p.y()) / qMax(1, height());
    float z2 = 1.0f - x * x - y * y;
    float z = z2 > 0.0f ? std::sqrt(z2) : 0.0f;
    return QVector3D(x, y, z).normalized();
}

QVector3D PointCloudView::cameraForward() const
{
    return m_orientation.conjugated().rotatedVector(QVector3D(0.0f, 0.0f, -1.0f));
}

QVector3D PointCloudView::cameraRight() const
{
    return m_orientation.conjugated().rotatedVector(QVector3D(1.0f, 0.0f, 0.0f));
}

QVector3D PointCloudView::cameraUp() const
{
    return m_orientation.conjugated().rotatedVector(QVector3D(0.0f, 1.0f, 0.0f));
}

QVector3D PointCloudView::orbitCameraPosition() const
{
    return m_target + m_orientation.conjugated().rotatedVector(QVector3D(0.0f, 0.0f, m_distance));
}

void PointCloudView::syncViewerPositionFromOrbit()
{
    m_viewerPosition = orbitCameraPosition();
}

void PointCloudView::syncOrbitTargetFromViewer()
{
    m_target = m_viewerPosition + cameraForward() * m_distance;
}

void PointCloudView::turnFlightCamera(const QPoint& delta)
{
    // Derive heading from the current view so presets and vertical views stay usable.
    const auto forward = cameraForward();
    const float horizontal = std::hypot(forward.x(), forward.y());
    const float heading = horizontal > 1e-5f ? std::atan2(forward.y(), forward.x())
                                             : std::atan2(cameraRight().x(), -cameraRight().y());
    constexpr float degreesPerPixel = 0.2f;
    const float yaw = qRadiansToDegrees(heading) - delta.x() * degreesPerPixel;
    const float pitch = std::clamp(qRadiansToDegrees(std::atan2(forward.z(), horizontal))
                                   - delta.y() * degreesPerPixel, -89.9f, 89.9f);
    m_orientation = QQuaternion::fromAxisAndAngle(1, 0, 0, -90.0f - pitch)
                  * QQuaternion::fromAxisAndAngle(0, 0, 1, 90.0f - yaw);
    syncOrbitTargetFromViewer();
    update();
}

void PointCloudView::advanceFlight()
{
    const float seconds = float(m_flightClock.nsecsElapsed()) * 1e-9f;
    m_flightClock.restart();
    const auto axis = [this](int positive, int negative) {
        return float(m_flightKeys.contains(positive) - m_flightKeys.contains(negative));
    };
    const QVector3D up(0, 0, 1);
    const auto forward = cameraForward();
    auto right = QVector3D::crossProduct(forward, up);
    if (right.lengthSquared() < 1e-10f) right = cameraRight();
    const auto direction = forward * axis(Qt::Key_W, Qt::Key_S)
                         + right.normalized() * axis(Qt::Key_D, Qt::Key_A)
                         + up * axis(Qt::Key_Q, Qt::Key_E);
    m_viewerPosition += direction.normalized() * (flightSpeed() * seconds);
    syncOrbitTargetFromViewer();
}

bool PointCloudView::handleFlightKey(QKeyEvent* event, bool pressed)
{
    if (m_projectionMode != ProjectionMode::Flight || m_selecting || m_crossSectionState.dragging) return false;
    const int key = event->key();
    if (key != Qt::Key_W && key != Qt::Key_A && key != Qt::Key_S && key != Qt::Key_D &&
        key != Qt::Key_Q && key != Qt::Key_E && key != Qt::Key_Shift) return false;
    if (pressed && (event->modifiers() & (Qt::ControlModifier | Qt::AltModifier | Qt::MetaModifier))) return false;
    if (event->isAutoRepeat()) return true;
    if (m_flightTimer.isActive()) advanceFlight();
    if (key == Qt::Key_Shift) {
        m_flightFast = pressed;
        m_flightSpeedHint.start();
        update();
    } else if (pressed) {
        m_flightFast = event->modifiers().testFlag(Qt::ShiftModifier);
        m_flightKeys.insert(key);
        if (!m_flightTimer.isActive()) {
            m_flightClock.start();
            m_flightTimer.start();
        }
    } else {
        m_flightKeys.remove(key);
        if (m_flightKeys.isEmpty()) {
            m_flightTimer.stop();
            update();
        }
    }
    return true;
}

void PointCloudView::stopFlight()
{
    m_flightTimer.stop();
    m_flightSpeedHint.stop();
    m_flightKeys.clear();
    m_flightFast = false;
}

void PointCloudView::focusOutEvent(QFocusEvent* event)
{
    stopFlight();
    QOpenGLWidget::focusOutEvent(event);
}

void PointCloudView::advanceSlamFollowSmoothing()
{
    if (m_projectionMode != ProjectionMode::SlamPoseFollow || !m_slamFollowPoseValid) {
        m_slamFollowSmoothingTimer->stop();
        m_slamFollowSmoothingClock.invalidate();
        return;
    }

    const float elapsedSeconds = float(m_slamFollowSmoothingClock.restart()) / 1000.0f;
    const float positionAlpha = 1.0f - std::exp(-elapsedSeconds / kSlamFollowPositionSmoothingSeconds);
    const float orientationAlpha = 1.0f - std::exp(-elapsedSeconds / kSlamFollowOrientationSmoothingSeconds);
    m_slamFollowPosition += (m_slamFollowTargetPosition - m_slamFollowPosition) * positionAlpha;
    m_slamFollowOrientation = QQuaternion::slerp(m_slamFollowOrientation,
                                                 m_slamFollowTargetOrientation,
                                                 orientationAlpha).normalized();

    const bool positionSettled = (m_slamFollowTargetPosition - m_slamFollowPosition).lengthSquared() < 1e-6f;
    const bool orientationSettled = std::abs(QQuaternion::dotProduct(m_slamFollowOrientation,
                                                                     m_slamFollowTargetOrientation)) > 0.999999f;
    if (positionSettled && orientationSettled) {
        m_slamFollowPosition = m_slamFollowTargetPosition;
        m_slamFollowOrientation = m_slamFollowTargetOrientation;
        m_slamFollowSmoothingTimer->stop();
        m_slamFollowSmoothingClock.invalidate();
    }
    update();
}

void PointCloudView::paintGL()
{
    if (!m_program) {
        return;
    }

    // QPainter overlays share this context and may leave platform-dependent state behind.
    // Establish the scene-rendering state before choosing the direct or EDL framebuffer.
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_STENCIL_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glDisable(GL_RASTERIZER_DISCARD);
    glDisable(GL_SAMPLE_ALPHA_TO_COVERAGE);
    glDisable(GL_SAMPLE_COVERAGE);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_PROGRAM_POINT_SIZE);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
    glDepthRange(0.0, 1.0);
    glClearDepth(1.0);
    glBlendEquation(GL_FUNC_ADD);

    bool edlActive = false;
    if (m_edlConfig.enabled && m_edlRenderer) {
        edlActive = m_edlRenderer->beginScene(edlPhysicalSize());
        if (!edlActive && !m_edlFallbackReported) {
            qWarning().noquote() << "EDL disabled for this view:" << m_edlRenderer->errorMessage();
            m_edlFallbackReported = true;
        } else if (edlActive) {
            m_edlFallbackReported = false;
        }
    }

    if (!edlActive) {
        glBindFramebuffer(GL_FRAMEBUFFER, defaultFramebufferObject());
        const QSize physicalSize = widgetPhysicalSize();
        glViewport(0, 0, physicalSize.width(), physicalSize.height());
    }
    if (m_backgroundTopColor == m_backgroundBottomColor) {
        glClearColor(m_backgroundTopColor.redF(), m_backgroundTopColor.greenF(), m_backgroundTopColor.blueF(), 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    } else {
        glDisable(GL_DEPTH_TEST);
        m_backgroundProgram->bind();
        m_backgroundProgram->setUniformValue("uTopColor", QVector3D(m_backgroundTopColor.redF(),
                                                                    m_backgroundTopColor.greenF(),
                                                                    m_backgroundTopColor.blueF()));
        m_backgroundProgram->setUniformValue("uBottomColor", QVector3D(m_backgroundBottomColor.redF(),
                                                                       m_backgroundBottomColor.greenF(),
                                                                       m_backgroundBottomColor.blueF()));
        m_backgroundVao.bind();
        glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
        m_backgroundVao.release();
        m_backgroundProgram->release();
        glClear(GL_DEPTH_BUFFER_BIT);
        glEnable(GL_DEPTH_TEST);
    }
    
    m_program->bind();
    syncPendingPointCloudBuffers();
    m_program->bind();
    
    // Playback and mouse events can also request a frame between timer ticks.
    if (m_flightTimer.isActive()) advanceFlight();

    // 1. 设置基础变换矩阵 (目标中心轨道相机模型)
    m_modelView.setToIdentity();

    // 动作 3：最后，将整个场景沿着 Z 轴推远，为相机腾出视野空间 (Distance)
    m_modelView.translate(0.0f, 0.0f, -m_distance);

    // 动作 2：然后，围绕当前的原点进行旋转 (Rotation)
    QMatrix4x4 rot = quaternionToMatrix(m_orientation);
    m_modelView = m_modelView * rot;

    // 动作 1：首先，把我们要观察的“目标点”移动到世界坐标系的原点 (Translation)
    m_modelView.translate(-m_target);
    if (m_projectionMode == ProjectionMode::Flight) {
        m_modelView.setToIdentity();
        m_modelView = m_modelView * rot;
        m_modelView.translate(-m_viewerPosition);
    } else if (m_projectionMode == ProjectionMode::SlamPoseFollow && m_slamFollowPoseValid) {
        const QVector3D forward = m_slamFollowOrientation.rotatedVector(QVector3D(1.0f, 0.0f, 0.0f));
        const QVector3D up = m_slamFollowOrientation.rotatedVector(QVector3D(0.0f, 0.0f, 1.0f));
        const QVector3D lookTarget = m_slamFollowPosition
            + forward * kSlamFollowLookAheadM
            + up * kSlamFollowTargetHeightM;
        const float yawRadians = qDegreesToRadians(m_slamFollowYawDeg);
        const float pitchRadians = qDegreesToRadians(m_slamFollowPitchDeg);
        const float horizontalDistance = m_slamFollowDistanceM * std::cos(pitchRadians);
        const QVector3D localCameraOffset(horizontalDistance * std::cos(yawRadians),
                                          horizontalDistance * std::sin(yawRadians),
                                          m_slamFollowDistanceM * std::sin(pitchRadians));
        const QVector3D cameraPosition = lookTarget
            + m_slamFollowOrientation.rotatedVector(localCameraOffset);
        const QVector3D viewDirection = (lookTarget - cameraPosition).normalized();
        m_modelView.setToIdentity();
        m_modelView.lookAt(cameraPosition, lookTarget, up);
        rot.setToIdentity();
        rot.lookAt(QVector3D(), viewDirection, up);
    }

    // 设置基础投影矩阵    
    m_projection.setToIdentity();
    const float cameraDistance = m_projectionMode == ProjectionMode::SlamPoseFollow
        ? m_slamFollowDistanceM
        : m_distance;
    const float nearPlane = std::clamp(cameraDistance * kNearPlaneDistanceRatio,
                                       kMinimumNearPlane,
                                       kDefaultNearPlane);
    float farPlane = qMax(1000.0f, cameraDistance * 10.0f); // 永远比当前视距大一个数量级
    const float fovY = 45.0f;
    const float aspect = float(qMax(1, width())) / float(qMax(1, height()));
    if (m_projectionMode != ProjectionMode::Orthographic) {
        m_projection.perspective(fovY, aspect, nearPlane, farPlane);
    } else {
        const float halfHeight = m_distance * std::tan((fovY * float(M_PI) / 180.0f) * 0.5f);
        const float halfWidth = halfHeight * aspect;
        m_projection.ortho(-halfWidth, halfWidth, -halfHeight, halfHeight, nearPlane, farPlane);
    }
    QMatrix3x3 normalMatrix;
    normalMatrix.setToIdentity();
    m_program->setUniformValue("modelView", m_modelView);
    m_program->setUniformValue("projection", m_projection);
    m_program->setUniformValue("normalMatrix", normalMatrix);
    m_program->setUniformValue("uPointSize", m_pointSize);
    m_program->setUniformValue("uPointOpacity", m_pointOpacity);
    m_program->setUniformValue("uModelLighting", 0);
    m_program->setUniformValue("uEdlPass", edlActive ? 1 : 0);
    auto setPrimitiveState = [this, edlActive](bool pointPrimitive, bool edlEligible) {
        m_program->setUniformValue("uPointPrimitive", pointPrimitive ? 1 : 0);
        m_program->setUniformValue("uEdlEligible", edlEligible ? 1 : 0);
        m_program->setUniformValue(
            "uRoundPointSplat",
            pointPrimitive && edlActive && m_edlConfig.roundPointSplat ? 1 : 0);
    };

    // ==========================================
    // 2. 绘制基础图元：网格 (注：坐标轴被移到了后面作为 Overlay 绘制)
    // ==========================================
    m_program->setUniformValue("uPersistEnabled", 0);
    setPrimitiveState(false, false);

    // ==========================================
    // 3. 准备绘制点云：恢复并设置点云的选择状态逻辑
    // ==========================================
    m_program->setUniformValue("uPersistEnabled", 0);
    m_program->setUniformValue("uPersistRect", QVector4D(0,0,0,0));
    m_program->setUniformValue("uSelModelView", QMatrix4x4());
    m_program->setUniformValue("uSelProjection", QMatrix4x4());
    m_program->setUniformValue("uViewport", QVector2D(0,0));
    m_program->setUniformValue("uDepthRange", QVector2D(0,0));

    // 4. 绘制点云
    setPrimitiveState(true, true);
    if (m_pointOpacity < 1.0f) {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    }
    if (!m_points.isEmpty()) {
        m_vao.bind();
        glDrawArrays(GL_POINTS, 0, m_points.size());
        m_vao.release();
    }
    if (m_crossSectionState.enabled && m_crossSectionState.initialized) {
        m_historyLastId = 0;
        for (const auto& segment : m_pointCloudSegments) {
            if (segment->clippedPointCount <= 0 || !segment->clippedVao.isCreated()) continue;
            segment->clippedVao.bind();
            glDrawArrays(GL_POINTS, 0, segment->clippedPointCount);
            segment->clippedVao.release();
        }
    } else if (!m_segmentBatches.empty()) {
        const int color = m_legendMode == 1 || (m_legendMode == 2 && m_legendGradientColors.size() == 33)
            ? m_legendMode : 0;
        m_program->setUniformValue("uWorldColor", color);
        m_program->setUniformValue("uWorldRange", m_legendMin, m_legendMax);
        if (color == 2) {
            QVector3D stops[33];
            for (int i = 0; i < 33; ++i) {
                const auto& c = m_legendGradientColors.at(i);
                stops[i] = QVector3D(c.redF(), c.greenF(), c.blueF());
            }
            m_program->setUniformValueArray("uElevation[0]", stops, 33);
        }
        drawPointCloudSegments(edlActive);
    }
    glDisable(GL_BLEND);
    m_program->setUniformValue("uPointOpacity", 1.0f);

    if (m_selectionLocked) {
        m_program->setUniformValue("uPersistEnabled", 0);
        m_program->setUniformValue("uPointSize", m_pointSize + 1.0f);
        glDepthFunc(GL_LEQUAL);
        if (m_selectionPointCount > 0 && m_selectionVao.isCreated()) {
            m_selectionVao.bind();
            glDrawArrays(GL_POINTS, 0, m_selectionPointCount);
            m_selectionVao.release();
        }
        for (const std::unique_ptr<PointCloudSegment>& segment : m_pointCloudSegments) {
            if (!segment || segment->selectedPointCount <= 0 || !segment->selectedVao.isCreated()) {
                continue;
            }
            segment->selectedVao.bind();
            glDrawArrays(GL_POINTS, 0, segment->selectedPointCount);
            segment->selectedVao.release();
        }
        glDepthFunc(GL_LESS);
        m_program->setUniformValue("uPointSize", m_pointSize);
    }

    uploadSlamRenderOverlayIfNeeded();
    m_program->setUniformValue("uPersistEnabled", 0);
    m_program->setUniformValue("uModelLighting", 0);
    setPrimitiveState(true, true);
    if (m_slamWorldFrameVertexCount > 0 && m_slamWorldFrameVao.isCreated()) {
        glDepthFunc(GL_LEQUAL);
        m_program->setUniformValue("uPointSize", m_slamRenderSnapshot.worldFramePointSizePx);
        m_slamWorldFrameVao.bind();
        glDrawArrays(GL_POINTS, 0, m_slamWorldFrameVertexCount);
        m_slamWorldFrameVao.release();
        m_program->setUniformValue("uPointSize", m_pointSize);
        glDepthFunc(GL_LESS);
    }
    if (m_slamBodyFrameVertexCount > 0 && m_slamBodyFrameVao.isCreated()) {
        m_program->setUniformValue("uPointSize", m_slamRenderSnapshot.bodyFramePointSizePx);
        m_slamBodyFrameVao.bind();
        glDrawArrays(GL_POINTS, 0, m_slamBodyFrameVertexCount);
        m_slamBodyFrameVao.release();
        m_program->setUniformValue("uPointSize", m_pointSize);
    }
    if (m_slamDynamicObjectVertexCount > 0 && m_slamDynamicObjectVao.isCreated()) {
        setPrimitiveState(true, false);
        m_program->setUniformValue("uPointSize", m_slamRenderSnapshot.dynamicObjectPointSizePx);
        m_slamDynamicObjectVao.bind();
        glDrawArrays(GL_POINTS, 0, m_slamDynamicObjectVertexCount);
        m_slamDynamicObjectVao.release();
        m_program->setUniformValue("uPointSize", m_pointSize);
    }
    if (m_slamFreeDomDynamicPointsVertexCount > 0 &&
        m_slamFreeDomDynamicPointsVao.isCreated()) {
        setPrimitiveState(true, false);
        m_program->setUniformValue("uPointSize", m_slamRenderSnapshot.dynamicObjectPointSizePx);
        m_slamFreeDomDynamicPointsVao.bind();
        glDrawArrays(GL_POINTS, 0, m_slamFreeDomDynamicPointsVertexCount);
        m_slamFreeDomDynamicPointsVao.release();
        m_program->setUniformValue("uPointSize", m_pointSize);
    }
    m_program->release();
    m_voxelProgram->bind();
    m_voxelProgram->setUniformValue("modelView", m_modelView);
    m_voxelProgram->setUniformValue("projection", m_projection);
    m_voxelProgram->setUniformValue("normalMatrix", m_modelView.normalMatrix());
    m_voxelProgram->setUniformValue("uVoxelSizeM", m_slamRenderSnapshot.freeDomVoxelSizeM);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    auto drawFreeDomVoxelLayer = [this](int instanceCount,
                                        QOpenGLVertexArrayObject& vao) {
        if (instanceCount <= 0 || !vao.isCreated()) {
            return;
        }
        vao.bind();
        glDrawArraysInstanced(GL_TRIANGLES, 0, m_freeDomVoxelCubeVertexCount, instanceCount);
        vao.release();
    };
    drawFreeDomVoxelLayer(m_slamFreeDomScanVoxelVertexCount, m_slamFreeDomScanVoxelVao);
    drawFreeDomVoxelLayer(m_slamFreeDomDynamicVoxelVertexCount, m_slamFreeDomDynamicVoxelVao);
    drawFreeDomVoxelLayer(m_slamFreeDomRaycastedVoxelVertexCount, m_slamFreeDomRaycastedVoxelVao);
    drawFreeDomVoxelLayer(m_slamFreeDomFreeVoxelVertexCount, m_slamFreeDomFreeVoxelVao);
    drawFreeDomVoxelLayer(m_slamFreeDomStaticVoxelVertexCount, m_slamFreeDomStaticVoxelVao);
    glDisable(GL_CULL_FACE);
    m_voxelProgram->release();
    m_program->bind();
    m_program->setUniformValue("modelView", m_modelView);
    m_program->setUniformValue("projection", m_projection);
    setPrimitiveState(true, false);
    m_program->setUniformValue("uPointSize", m_slamRenderSnapshot.freeDomEnhancedPointSizePx);
    if (m_slamFreeDomEnhancedVertexCount > 0 && m_slamFreeDomEnhancedVao.isCreated()) {
        m_slamFreeDomEnhancedVao.bind();
        glDrawArrays(GL_POINTS, 0, m_slamFreeDomEnhancedVertexCount);
        m_slamFreeDomEnhancedVao.release();
    }
    m_program->setUniformValue("uPointSize", m_pointSize);

    if (m_stlModelVisible && !m_stlModelVertices.isEmpty()) {
        setPrimitiveState(false, false);
        m_program->setUniformValue("uPersistEnabled", 0);
        m_program->setUniformValue("normalMatrix", m_modelView.normalMatrix());
        m_program->setUniformValue("uModelLighting", 1);
        glEnable(GL_DEPTH_TEST);
        m_stlModelVao.bind();
        glDrawArrays(GL_TRIANGLES, 0, m_stlModelVertices.size());
        m_stlModelVao.release();
        m_program->setUniformValue("uModelLighting", 0);
    }

    if (edlActive) {
        m_program->release();
        const QSize physicalSize = widgetPhysicalSize();
        const float projectionRadiusScale = m_projectionMode == ProjectionMode::Orthographic ? 0.4f : 1.0f;
        const float physicalRadius = m_edlConfig.radiusPx
            * projectionRadiusScale
            * float(devicePixelRatioF())
            * m_edlConfig.renderScale;
        m_edlRenderer->composite(defaultFramebufferObject(),
                                 physicalSize,
                                 m_edlConfig,
                                 physicalRadius,
                                 nearPlane,
                                 farPlane,
                                 m_projectionMode != ProjectionMode::Orthographic);
        glDepthMask(GL_TRUE);
        m_program->bind();
        m_program->setUniformValue("modelView", m_modelView);
        m_program->setUniformValue("projection", m_projection);
        m_program->setUniformValue("normalMatrix", normalMatrix);
        m_program->setUniformValue("uPointSize", m_pointSize);
        m_program->setUniformValue("uModelLighting", 0);
        m_program->setUniformValue("uEdlPass", 0);
        m_program->setUniformValue("uPersistEnabled", 0);
        setPrimitiveState(false, false);
    }

    // Composite the grid after qEDL; its alpha is opacity, never a qEDL category.
    if (m_gridVisible) {
        m_program->release();
        drawGrid(edlActive);
        m_program->bind();
    }

    if (m_slamPoseAxisVertexCount > 0 && m_slamPoseAxisVao.isCreated()) {
        glDisable(GL_DEPTH_TEST);
        m_slamPoseAxisVao.bind();
        glDrawArrays(GL_TRIANGLES, 0, m_slamPoseAxisVertexCount);
        m_slamPoseAxisVao.release();
        glEnable(GL_DEPTH_TEST);
    }

    if (m_crossSectionState.enabled && m_crossSectionState.initialized) {
        const PointCloudCrossSection::Camera camera = crossSectionCamera();
        QVector<PointCloudCrossSection::ColoredVertex> crossSectionLines =
            PointCloudCrossSection::buildBoxLines(m_crossSectionState);
        m_crossSectionBoxLineVertexCount = crossSectionLines.size();
        crossSectionLines += PointCloudCrossSection::buildGizmoLines(m_crossSectionState, camera);
        const QVector<PointCloudCrossSection::ColoredVertex> crossSectionTriangles =
            PointCloudCrossSection::buildGizmoTriangles(m_crossSectionState, camera);
        uploadCrossSectionLines(crossSectionLines);
        uploadCrossSectionTriangles(crossSectionTriangles);

        m_program->setUniformValue("uPersistEnabled", 0);
        setPrimitiveState(false, false);
        glDisable(GL_DEPTH_TEST);
        m_crossSectionTriangleVao.bind();
        glDrawArrays(GL_TRIANGLES, 0, m_crossSectionTriangleVertexCount);
        m_crossSectionTriangleVao.release();
        m_crossSectionVao.bind();
        glLineWidth(std::min(2.0f, m_maxLineWidth));
        glDrawArrays(GL_LINES, 0, m_crossSectionBoxLineVertexCount);
        glLineWidth(std::min(3.5f, m_maxLineWidth));
        glDrawArrays(GL_LINES,
                     m_crossSectionBoxLineVertexCount,
                     m_crossSectionVertexCount - m_crossSectionBoxLineVertexCount);
        m_crossSectionVao.release();
        glLineWidth(1.0f);
        glEnable(GL_DEPTH_TEST);
    }
    
    // ==========================================
    // 4.5 绘制 Overlay 坐标轴 (固定在左下角)
    // ==========================================
    // 临时关闭深度测试，确保坐标轴不会被网格或点云遮挡
    glDisable(GL_DEPTH_TEST);
    m_program->setUniformValue("uPersistEnabled", 0);
    setPrimitiveState(false, false);

    QMatrix4x4 overlayProj;
    // 构建正交投影，左下角为(0,0)，宽高为像素分辨率
    overlayProj.ortho(0.0f, float(width()), 0.0f, float(height()), -1000.0f, 1000.0f);
    
    QMatrix4x4 overlayMV;
    float padding = 85.0f;     // 原点距离屏幕左下角的像素距离
    float axisLength = 40.0f;  // 轴在屏幕上的像素长度（假设 VAO 中线条长度是 1.0）
    
    overlayMV.translate(padding, padding, 0.0f); 
    overlayMV = overlayMV * quaternionToMatrix(m_orientation); // 只应用场景旋转，没有平移
    overlayMV.scale(axisLength);

    m_program->setUniformValue("projection", overlayProj);
    m_program->setUniformValue("modelView", overlayMV);

    glLineWidth(std::min(3.0f, m_maxLineWidth));
    m_axesVao.bind();
    glDrawArrays(GL_LINES, 0, m_axesLineVertexCount);
    glDrawArrays(GL_TRIANGLES, m_axesLineVertexCount, m_axesTriangleVertexCount);
    m_axesVao.release();
    glLineWidth(1.0f);

    // 恢复深度测试并解绑着色器
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
    m_program->release();

    // ==========================================
    // 5. 绘制 2D 叠加层 (文本、UI组件等)
    // ==========================================

    // Windows 的 OpenGL 核心模式通常将 glLineWidth 钳制为 1 px。
    // 将轨迹投影到屏幕后交给 QPainter 绘制，使首选项中的像素线宽真实生效。
    if (m_slamRenderSnapshot.trajectoryVertices.size() > 1 ||
        m_slamRenderSnapshot.loopClosureVertices.size() > 1) {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        const QMatrix4x4 mvp = m_projection * m_modelView;
        const qreal lineWidth = qreal(m_slamRenderSnapshot.trajectoryLineWidthPx);

        const auto screenLines = [&](const QVector<SlamRenderVertex>& vertices, int step) {
            QVector<QLineF> lines;
            lines.reserve(step == 1 ? vertices.size() - 1 : vertices.size() / 2);
            for (int i = 0; i + 1 < vertices.size(); i += step) {
                const SlamRenderVertex& a = vertices.at(i);
                const SlamRenderVertex& b = vertices.at(i + 1);
                QPointF screenA;
                QPointF screenB;
                if (projectClippedSegmentToScreen(QVector3D(a.x, a.y, a.z),
                                                  QVector3D(b.x, b.y, b.z),
                                                  mvp,
                                                  width(),
                                                  height(),
                                                  screenA,
                                                  screenB)) {
                    lines.push_back(QLineF(screenA, screenB));
                }
            }
            return lines;
        };

        if (m_slamRenderSnapshot.trajectoryVertices.size() > 1) {
            const SlamRenderVertex& color = m_slamRenderSnapshot.trajectoryVertices.front();
            QPen pen(QColor::fromRgbF(color.r, color.g, color.b));
            pen.setWidthF(lineWidth);
            pen.setCapStyle(Qt::RoundCap);
            pen.setJoinStyle(Qt::RoundJoin);
            painter.setPen(pen);
            painter.drawLines(screenLines(m_slamRenderSnapshot.trajectoryVertices, 1));
        }
        if (m_slamRenderSnapshot.loopClosureVertices.size() > 1) {
            const SlamRenderVertex& color = m_slamRenderSnapshot.loopClosureVertices.front();
            QPen pen(QColor::fromRgbF(color.r, color.g, color.b));
            pen.setWidthF(lineWidth);
            pen.setCapStyle(Qt::RoundCap);
            painter.setPen(pen);
            painter.drawLines(screenLines(m_slamRenderSnapshot.loopClosureVertices, 2));
        }
    }

    // 绘制坐标轴标签 "X", "Y", "Z" (基于 Overlay 轴的位置)
    {
        QPainter painter(this);
        painter.setRenderHint(QPainter::TextAntialiasing, true);
        painter.setPen(Qt::white);
        QFont f = painter.font();
        f.setBold(true);
        painter.setFont(f);

        QVector3D tips[] = { QVector3D(1.0f, 0, 0), QVector3D(0, 1.0f, 0), QVector3D(0, 0, 1.0f) };
        QString labels[] = { "X", "Y", "Z" };

        float labelRadius = axisLength + 12.0f; // 标签离原点的距离比轴长一点

        for (int i = 0; i < 3; ++i) {
            // 仅使用场景的旋转矩阵来推算 X, Y 的偏移
            QVector3D rotatedPos = rot * (tips[i] * labelRadius);
            
            // OpenGL的正交矩阵原点在左下角，而QPainter原点在左上角
            // x = padding + rotatedPos.x()
            // y_gl = padding + rotatedPos.y()  ->  y_painter = height() - y_gl
            int sx = int(padding + rotatedPos.x());
            int sy = int(height() - (padding + rotatedPos.y()));

            // // 可选：利用 rotatedPos.z() 实现背面轴标签置灰或半透明
            // if (rotatedPos.z() < -10.0f) {
            //     painter.setPen(QColor(150, 150, 150, 180)); // 偏向内部变暗
            // } else {
            //     painter.setPen(Qt::white);
            // }
            painter.setPen(Qt::white);

            // 微调居中，让字母正中心对准坐标
            painter.drawText(sx - 4, sy + 4, labels[i]); 
        }
    }

    if (m_gridVisible && m_gridConfig.showScale) {
        QPainter painter(this);
        painter.setRenderHint(QPainter::TextAntialiasing, true);
        QFont font = painter.font();
        font.setPixelSize(12);
        painter.setFont(font);
        const QFontMetrics fm(painter.font());
        const QMatrix4x4 mvp = m_projection * m_modelView;
        const QMatrix4x4 inverseMvp = mvp.inverted();
        const QVector3D eye = m_modelView.inverted().map(QVector3D());
        const bool perspective = m_projectionMode != ProjectionMode::Orthographic;
        const float labelRange = m_gridConfig.range;
        const bool darkBackground = m_backgroundBottomColor.lightnessF() < 0.5;
        const float foreground = darkBackground ? 0.78f : 0.22f;
        const QColor labelColor = QColor::fromRgbF(
            m_gridConfig.color.redF() * 0.35f + foreground * 0.65f,
            m_gridConfig.color.greenF() * 0.35f + foreground * 0.65f,
            m_gridConfig.color.blueF() * 0.35f + foreground * 0.65f);
        struct GridLabel {
            float distanceSquared;
            float opacity;
            QString text;
            QRectF rect;
            QRectF bounds;
        };
        QVector<GridLabel> labels;
        const QRectF indicatorBounds(20, height() - 150, 130, 130);
        for (int axis = 0; axis < 2; ++axis) {
            const QVector3D direction = axis == 0 ? QVector3D(1, 0, 0) : QVector3D(0, 1, 0);
            QVector4D clipA = mvp * QVector4D(direction * -labelRange, 1.0f);
            QVector4D clipB = mvp * QVector4D(direction * labelRange, 1.0f);
            if (!clipHomogeneousSegment(clipA, clipB)) continue;
            const QLineF axisLine(clipToScreenPoint(clipA, width(), height()),
                                  clipToScreenPoint(clipB, width(), height()));
            if (axisLine.length() < 1.0) continue;
            // Keep labels on one oriented side of the whole axis, without screen-quadrant flips.
            const QPointF normal(-axisLine.dy() / axisLine.length(), axisLine.dx() / axisLine.length());
            const QVector3D worldA = (inverseMvp * clipA).toVector3DAffine();
            const QVector3D worldB = (inverseMvp * clipB).toVector3DAffine();
            const float low = axis == 0 ? worldA.x() : worldA.y();
            const float high = axis == 0 ? worldB.x() : worldB.y();
            const int first = int(std::ceil(low / m_gridLabelStep));
            const int last = int(std::floor(high / m_gridLabelStep));
            for (int tick = first; tick <= last; ++tick) {
                if (tick == 0) continue;
                const float value = float(tick) * m_gridLabelStep;
                const QVector3D anchor = direction * value;
                const float viewDepth = -m_modelView.map(anchor).z();
                const float densityFootprint = m_gridDensityScale
                    * (perspective ? viewDepth * viewDepth : 1.0f);
                const float visibility = gridFade(densityFootprint / m_gridFadeStep,
                    1.0f / kGridDensityFadeStartPx, 1.0f / kGridDensityFadeEndPx)
                    * gridFade(std::abs(value), labelRange * kGridRangeFadeStart, labelRange);
                if (visibility <= 0.001f) continue;
                const QString label = QString::number(value, 'g', 4) + QStringLiteral(" m");
                ProjectedScreenPoint projected;
                if (!projectVisiblePointToScreen(QVector4D(anchor, 1.0f), mvp,
                                                  width(), height(), projected)) continue;
                QRectF textRect(0, 0, fm.horizontalAdvance(label) + 2, fm.height());
                const qreal offset = 6.0 + std::abs(normal.x()) * textRect.width() * 0.5
                                         + std::abs(normal.y()) * textRect.height() * 0.5;
                textRect.moveCenter(QPointF(projected.x, projected.y) + normal * offset);
                const QRectF bounds = textRect.adjusted(-6, -4, 6, 4);
                if (!QRectF(rect()).contains(bounds)) continue;
                if (bounds.intersects(indicatorBounds)) continue;
                labels.append({(anchor - eye).lengthSquared(), visibility, label, textRect, bounds});
            }
        }
        std::stable_sort(labels.begin(), labels.end(), [](const GridLabel& a, const GridLabel& b) {
            return a.distanceSquared < b.distanceSquared;
        });
        QVector<QRectF> labelBounds;
        for (const GridLabel& label : labels) {
            // Both axes share one distance cutoff. Once a near label cannot fit, hide
            // every farther label instead of skipping it and resuming farther away.
            if (std::any_of(labelBounds.cbegin(), labelBounds.cend(),
                            [&label](const QRectF& other) { return label.bounds.intersects(other); })) break;
            labelBounds.append(label.bounds);
            QColor color = labelColor;
            color.setAlphaF(label.opacity);
            painter.setPen(color);
            painter.drawText(label.rect, Qt::AlignCenter, label.text);
        }
    }

    if (m_measureMode && !m_measurement.points.isEmpty()) {
        const auto& m = m_measurement;
        const auto mvp = m_projection * m_modelView;
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        const QColor accent("#ffb84c");
        auto label = [&](const QPointF& origin, const QString& text, bool below = false, bool left = false) {
            const auto fm = painter.fontMetrics();
            QRectF box(origin + QPointF(8, below ? 6 : -fm.height() - 8), QSizeF(fm.horizontalAdvance(text) + 12, fm.height() + 4));
            if (left) box.moveRight(origin.x() - 8);
            box.moveLeft(qBound(2.0, box.left(), width() - box.width() - 2));
            box.moveTop(qBound(2.0, box.top(), height() - box.height() - 2));
            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(18, 25, 36, 215));
            painter.drawRoundedRect(box, 4, 4);
            painter.setPen(Qt::white);
            painter.drawText(box, Qt::AlignCenter, text);
        };
        const bool triangle = m.tool == MeasureTool::Angle && m.complete();
        ProjectedScreenPoint centroid;
        const bool placeOutside = triangle && projectVisiblePointToScreen(
            QVector4D((m.position(0) + m.position(1) + m.position(2)) / 3.0f, 1), mvp, width(), height(), centroid);
        const int segments = triangle ? 3 : int(m.points.size()) - 1;
        for (int i = 0; i < segments; ++i) {
            QPointF a, b;
            if (!projectClippedSegmentToScreen(m.position(i), m.position((i + 1) % 3), mvp, width(), height(), a, b)) continue;
            painter.setPen(QPen(accent, 2));
            painter.drawLine(a, b);
            if (m.tool == MeasureTool::Distance) label((a + b) * 0.5, m.resultText());
        }
        for (int i = 0; i < m.points.size(); ++i) {
            ProjectedScreenPoint screen;
            if (!projectVisiblePointToScreen(QVector4D(m.position(i), 1), mvp, width(), height(), screen)) continue;
            const QPointF center(screen.x, screen.y);
            painter.setBrush(accent);
            painter.setPen(QPen(QColor("#252b34"), 1.5));
            painter.drawEllipse(center, 5, 5);
            QString name(QChar('A' + i));
            if (triangle) name += "  " + m.angleText(i);
            if (m.tool == MeasureTool::Point) name = "P  " + m.resultText();
            const bool below = placeOutside ? screen.y >= centroid.y : m.tool == MeasureTool::Distance;
            label(center, name, below, placeOutside && screen.x < centroid.x);
        }
    }

    if (m_projectionMode == ProjectionMode::Flight && m_flightSpeedHint.isActive()) {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        const QString text = QString("飞行速度  %1 m/s%2").arg(flightSpeed(), 0, 'f', 2)
            .arg(m_flightFast ? "  ·  Shift ×4" : "");
        const auto fm = painter.fontMetrics();
        QRect box(0, 0, fm.horizontalAdvance(text) + 28, fm.height() + 12);
        box.moveCenter(QPoint(width() / 2, height() - 36));
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(18, 25, 36, 215));
        painter.drawRoundedRect(box, 6, 6);
        painter.setPen(Qt::white);
        painter.drawText(box, Qt::AlignCenter, text);
    }

    // 右下角图例 (保持不变)
    if (m_legendVisible) {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.setRenderHint(QPainter::TextAntialiasing, true);
        painter.setPen(Qt::white);
 
         // 定义尺寸参数
         const int barWidth = 18;
         const int barHeight = 160;
         const int margin = 14;
         const int tickLen = 6;
         const int labelSpacing = 4;
 
         // 字体与标题
         painter.setPen(Qt::white);
         QFont f = painter.font();
         f.setPointSizeF(f.pointSizeF()*0.9f);
         f.setItalic(true);
         painter.setFont(f);
         QFontMetrics fm(painter.font());

         if (m_legendMode == 4) {
             const int swatchSize = 14;
             const int rowGap = 6;
             const int rowHeight = swatchSize + rowGap;
             const int titleHeight = 18;
             const int rightPadding = 10;
             int labelMaxWidth = 0;
             for (int i = 0; i < m_lineLegendColors.size(); ++i) {
                 labelMaxWidth = std::max(labelMaxWidth, fm.horizontalAdvance(QString("Line %1").arg(m_lineLegendNumbers.at(i))));
             }
             const int legendWidth = swatchSize + 8 + labelMaxWidth + rightPadding;
             const int legendHeight = titleHeight + 8 + m_lineLegendColors.size() * rowHeight - rowGap;
             const int left = width() - margin - legendWidth;
             const int top = height() - margin - legendHeight;
             painter.drawText(QRect(left, top, legendWidth, titleHeight), Qt::AlignLeft | Qt::AlignVCenter, "Line");
             int y = top + titleHeight + 8;
             for (int i = 0; i < m_lineLegendColors.size(); ++i) {
                 const QString label = QString("Line %1").arg(m_lineLegendNumbers.at(i));
                 const QRect swatch(left, y, swatchSize, swatchSize);
                 painter.fillRect(swatch, m_lineLegendColors.at(i));
                 painter.setPen(QColor(255,255,255,200));
                 painter.drawRect(swatch.adjusted(0,0,-1,-1));
                 painter.setPen(Qt::white);
                 painter.drawText(QRect(swatch.right() + 8, y - 2, labelMaxWidth + rightPadding, swatchSize + 4),
                                  Qt::AlignLeft | Qt::AlignVCenter,
                                  label);
                 y += rowHeight;
             }
         } else {
 
         // 准备标签文本并计算最大宽度
         QString title;
         switch (m_legendMode) {
             case 0: title = "Reflectivity"; break;
             case 1: title = "Distance"; break;
             case 2: title = "Elevation"; break;
             case 3: title = "Color"; break;
             case 4: title = "Line"; break;
             case PointCloudColorizer::kColorByTag: title = "Tag"; break;
             default: title = "Unknown"; break;
         }
         const bool byteLegend = m_legendMode == 0 || m_legendMode == PointCloudColorizer::kColorByTag;
         const int byteMin = int(m_legendMin);
         const int byteSpan = int(m_legendMax) - byteMin;
         const int byteIntervals = std::min(5, byteSpan);
         QStringList tickLabels;
         if (byteLegend) {
             for (int i = byteIntervals; i >= 0; --i) {
                 tickLabels.append(QString::number(byteMin + (i * byteSpan + byteIntervals / 2) / byteIntervals));
             }
         } else if (m_legendMode == 1 || m_legendMode == 2) {
             auto fmt = [](float v) { return QString::number(v, 'f', 2); };
             tickLabels = { fmt(m_legendMax), fmt((m_legendMin + m_legendMax) * 0.5f), fmt(m_legendMin) };
         } else {
             tickLabels = {};
         }
         int labelMaxWidth = 0;
         for (const QString& s : tickLabels) labelMaxWidth = std::max(labelMaxWidth, fm.horizontalAdvance(s));
 
         // 计算图例总宽度并放置在右下角，保证标签不裁剪
         int legendWidth = barWidth + tickLen + labelSpacing + (tickLabels.isEmpty() ? 0 : labelMaxWidth);
         int barLeft = width() - margin - legendWidth;
         QRect barRect(barLeft, height() - margin - barHeight, barWidth, barHeight);
 
         // 背景透明，不绘制背景
 
         // 渐变：点云着色和图例共用同一组颜色节点
         QLinearGradient grad(barRect.topLeft(), barRect.bottomLeft());
         auto addGradientStops = [this, &grad]() {
             const int colorCount = int(m_legendGradientColors.size());
             const int last = colorCount - 1;
             for (int i = 0; i < colorCount; ++i) {
                 grad.setColorAt(1.0 - double(i) / double(last), m_legendGradientColors.at(i));
             }
         };
         auto addDistanceStops = [&grad]() {
             grad.setColorAt(0.00, QColor(255,   0,   0));
             grad.setColorAt(0.25, QColor(255, 255,   0));
             grad.setColorAt(0.50, QColor(  0, 255,   0));
             grad.setColorAt(0.75, QColor(  0, 255, 255));
             grad.setColorAt(1.00, QColor(  0,   0, 255));
         };
         if (byteLegend) addGradientStops();
         else if (m_legendMode == 1) addDistanceStops();
         else if (m_legendMode == 2) addGradientStops();
         else { grad.setColorAt(0.0, Qt::white); grad.setColorAt(1.0, Qt::white); }
 
         painter.fillRect(barRect, QBrush(grad));
         painter.setPen(QColor(255,255,255,200));
         painter.drawRect(barRect.adjusted(0,0,-1,-1));
 
         // 标题
         painter.setPen(Qt::white);
         QRect titleRect(barLeft - 6, barRect.top() - 30, legendWidth + 12, 18);
         painter.drawText(titleRect, Qt::AlignLeft | Qt::AlignVCenter, title);
 
         // 刻度
         auto drawTick = [&](float norm, const QString& label) {
             int y = barRect.top() + int((1.0f - norm) * barRect.height());
             painter.drawLine(barRect.right() + 2, y, barRect.right() + 2 + tickLen, y);
             painter.drawText(barRect.right() + 2 + tickLen + labelSpacing, y + 4, label);
         };
         if (byteLegend) {
             for (const QString& label : tickLabels) {
                 drawTick(float(label.toInt() - byteMin) / byteSpan, label);
             }
         } else if (m_legendMode == 1 || m_legendMode == 2) {
             auto fmt = [](float v) { return QString::number(v, 'f', 2); };
             drawTick(1.0f, fmt(m_legendMax));
             drawTick(0.5f, fmt((m_legendMin + m_legendMax) * 0.5f));
             drawTick(0.0f, fmt(m_legendMin));
         }
         }
     }

    if (m_selecting) {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);
        painter.setBrush(QColor(47, 140, 255, 40));
        painter.setPen(QPen(QColor("#50adff"), 1.5));
        if (m_selectionShape == SelectionShape::Rectangle) {
            painter.drawRect(m_selectionRect().adjusted(0, 0, -1, -1));
        } else {
            QPolygon preview = m_outline;
            preview << m_selEnd;
            painter.drawPolygon(preview, Qt::OddEvenFill);
            if (m_selectionShape == SelectionShape::Polygon) {
                painter.setBrush(QColor("#50adff"));
                for (const auto& vertex : m_outline) painter.drawEllipse(vertex, 3, 3);
            }
        }
    }
}

void PointCloudView::setEdlConfig(const EdlConfig& config)
{
    m_historyLastId = 0;
    const bool releaseFramebuffer = m_edlConfig.enabled && !config.enabled &&
                                    m_edlRenderer && context();
    m_edlConfig = config;
    m_edlFallbackReported = false;
    if (releaseFramebuffer) {
        ScopedOpenGLContext current(this);
        m_edlRenderer->destroyFramebuffer();
    }
    update();
}

void PointCloudView::setSlamFollowPose(const SlamRenderPose& pose)
{
    Q_ASSERT(qApp);
    Q_ASSERT(QThread::currentThread() == qApp->thread());
    const bool hadValidPose = m_slamFollowPoseValid;
    m_slamFollowPoseValid = pose.valid;
    if (pose.valid) {
        m_slamFollowTargetPosition = QVector3D(pose.tx, pose.ty, pose.tz);
        m_slamFollowTargetOrientation = QQuaternion(pose.qw, pose.qx, pose.qy, pose.qz).normalized();
        if (!hadValidPose) {
            m_slamFollowPosition = m_slamFollowTargetPosition;
            m_slamFollowOrientation = m_slamFollowTargetOrientation;
        } else if (m_projectionMode == ProjectionMode::SlamPoseFollow &&
                   !m_slamFollowSmoothingTimer->isActive()) {
            m_slamFollowSmoothingClock.start();
            m_slamFollowSmoothingTimer->start();
        }
    } else {
        m_slamFollowSmoothingTimer->stop();
        m_slamFollowSmoothingClock.invalidate();
    }
    if (m_projectionMode == ProjectionMode::SlamPoseFollow) {
        update();
    }
}

bool PointCloudView::isEdlSupported() const
{
    return m_edlRenderer && m_edlRenderer->isSupported();
}

QString PointCloudView::edlErrorMessage() const
{
    return m_edlRenderer ? m_edlRenderer->errorMessage()
                         : QStringLiteral("EDL renderer is not initialized");
}

QSize PointCloudView::widgetPhysicalSize() const
{
    const qreal dpr = devicePixelRatioF();
    return QSize(qMax(1, int(std::lround(width() * dpr))),
                 qMax(1, int(std::lround(height() * dpr))));
}

QSize PointCloudView::edlPhysicalSize() const
{
    const qreal scale = devicePixelRatioF() * m_edlConfig.renderScale;
    return QSize(qMax(1, int(std::lround(width() * scale))),
                 qMax(1, int(std::lround(height() * scale))));
}

void PointCloudView::resizeGL(int w, int h)
{
    glViewport(0, 0, w * devicePixelRatioF(), h * devicePixelRatioF());
}

void PointCloudView::hideEvent(QHideEvent* event)
{
    stopFlight();
    if (m_edlRenderer && context()) {
        ScopedOpenGLContext current(this);
        m_edlRenderer->destroyFramebuffer();
    }
    QOpenGLWidget::hideEvent(event);
}

void PointCloudView::pickMeasurementPoint(const QPoint& pos)
{
    PointCloudPoint point;
    if (!pickNearestPoint(pos, point)) return;
    auto& m = m_measurement;
    if (m.complete()) m.points.clear();
    if (m.tool == MeasureTool::Angle) {
        for (const auto& p : std::as_const(m.points)) {
            if (p.x == point.x && p.y == point.y && p.z == point.z) return;
        }
    }
    m.points.append(point);
    emit measurementUpdated();
    update();
}

void PointCloudView::mousePressEvent(QMouseEvent *event)
{
    m_lastMousePos = event->pos();
    m_activeButton = event->button();
    m_mousePressed = true;

    if (m_crossSectionState.enabled &&
        event->button() == Qt::LeftButton &&
        PointCloudCrossSection::beginDrag(m_crossSectionState, crossSectionCamera(), event->pos())) {
        stopFlight();
        setCursor(Qt::ClosedHandCursor);
        update();
        return;
    }

    m_measureClickPending = m_measureMode && event->button() == Qt::LeftButton;
    if (m_measureClickPending) return;

    const bool startSelection = event->button() == Qt::LeftButton && (event->modifiers() & Qt::ControlModifier);
    if (m_selectionModeEnabled && (startSelection || m_selecting)) {
        if (!m_selecting) {
            stopFlight();
            clearSelectionRegion();
            m_selecting = true;
            m_selStart = event->pos();
            setMouseTracking(true);
        }
        if (m_selectionShape == SelectionShape::Polygon && event->button() == Qt::RightButton) {
            finishSelection();
            return;
        }
        m_selEnd = event->pos();
        if (m_selectionShape != SelectionShape::Rectangle && event->button() == Qt::LeftButton)
            m_outline << m_selEnd;
        update();
        return;
    }
    // 相机操作：左键旋转 或 中键/右键平移
    const bool followOrbit = m_projectionMode == ProjectionMode::SlamPoseFollow &&
                             event->button() == Qt::LeftButton &&
                             !(event->modifiers() & Qt::ControlModifier);
    if (followOrbit ||
        (m_projectionMode != ProjectionMode::SlamPoseFollow &&
         ((event->button() == Qt::LeftButton && !(event->modifiers() & Qt::ControlModifier)) ||
          event->button() == Qt::MiddleButton ||
          event->button() == Qt::RightButton))) {
        setCursor(Qt::ClosedHandCursor);
    }
}

void PointCloudView::mouseMoveEvent(QMouseEvent *event)
{
    if (m_selecting) {
        m_selEnd = event->pos();
        if (m_selectionShape == SelectionShape::Lasso && (m_selEnd - m_outline.last()).manhattanLength() >= 2)
            m_outline << m_selEnd;
        update();
        return;
    }
    if (!m_mousePressed) {
        if (m_crossSectionState.enabled) {
            const bool changed = PointCloudCrossSection::updateHover(m_crossSectionState, crossSectionCamera(), event->pos());
            if (m_crossSectionState.hoverHandle != PointCloudCrossSection::HandleType::None) {
                setCursor(Qt::PointingHandCursor);
            } else {
                setCursor(Qt::ArrowCursor);
            }
            if (changed) {
                update();
            }
        }
        return;
    }
    
    QPoint delta = event->pos() - m_lastMousePos;

    if (m_measureClickPending) {
        if (delta.manhattanLength() < QApplication::startDragDistance()) return;
        m_measureClickPending = false;
        setCursor(Qt::ClosedHandCursor);
    }

    if (m_crossSectionState.dragging) {
        PointCloudCrossSection::updateDrag(m_crossSectionState, crossSectionCamera(), event->pos());
        requestCrossSectionClip(false);
        update();
        return;
    }

    if (m_projectionMode == ProjectionMode::SlamPoseFollow) {
        if (m_activeButton == Qt::LeftButton && !(event->modifiers() & Qt::ControlModifier)) {
            m_slamFollowYawDeg = std::remainder(
                m_slamFollowYawDeg - float(delta.x()) * kSlamFollowOrbitSensitivityDeg,
                360.0f);
            m_slamFollowPitchDeg = std::clamp(
                m_slamFollowPitchDeg + float(delta.y()) * kSlamFollowOrbitSensitivityDeg,
                -85.0f,
                85.0f);
            update();
        }
        m_lastMousePos = event->pos();
        return;
    }
    if (m_activeButton == Qt::LeftButton) {
        if (m_projectionMode == ProjectionMode::Flight) {
            turnFlightCamera(delta);
            m_lastMousePos = event->pos();
            return;
        }
        QVector3D va = mapToArcball(m_lastMousePos);
        QVector3D vb = mapToArcball(event->pos());
        QVector3D axis = QVector3D::crossProduct(va, vb);
        float dot = std::clamp(QVector3D::dotProduct(va, vb), -1.0f, 1.0f);
        float angle = std::acos(dot);
        if (axis.lengthSquared() > 1e-6f && angle > 1e-6f) {
            QQuaternion dq = QQuaternion::fromAxisAndAngle(axis.normalized(), angle * 180.0f / float(M_PI));
            m_orientation = dq * m_orientation;
        }
    } else if (m_activeButton == Qt::MiddleButton || m_activeButton == Qt::RightButton) {
        // --- 新的平移逻辑 ---
        float aspect = (float)qMax(1, width()) / (float)qMax(1, height());
        float fovy_rad = 45.0f * float(M_PI) / 180.0f;
        
        // 计算当前距离下，屏幕像素对应的世界坐标尺寸
        float factor = 2.0f * m_distance * std::tan(fovy_rad * 0.5f);
        float worldPerPixelY = factor / (float)qMax(1, height());
        float worldPerPixelX = worldPerPixelY * aspect;

        // 计算相机当前在世界坐标系下的局部坐标轴（右方向和上方向）
        // 这里使用 m_orientation 的共轭来获取逆变换方向
        QVector3D cameraRight = this->cameraRight();
        QVector3D cameraUp = this->cameraUp();

        // 更新观察中心或观察者相机位置
        const QVector3D cameraDelta = -cameraRight * (delta.x() * worldPerPixelX)
                                    + cameraUp * (delta.y() * worldPerPixelY);
        if (m_projectionMode == ProjectionMode::Flight) {
            m_viewerPosition += cameraDelta;
        } else {
            m_target += cameraDelta;
        }
    }
    
    m_lastMousePos = event->pos();
    update();
}

void PointCloudView::mouseReleaseEvent(QMouseEvent *event)
{
    if (m_measureClickPending && event->button() == Qt::LeftButton) {
        m_measureClickPending = false;
        if ((event->pos() - m_lastMousePos).manhattanLength() < QApplication::startDragDistance())
            pickMeasurementPoint(m_lastMousePos);
    }
    if (m_crossSectionState.dragging) {
        PointCloudCrossSection::endDrag(m_crossSectionState);
        requestCrossSectionClip(true);
        m_mousePressed = false;
        m_activeButton = Qt::NoButton;
        setCursor(Qt::ArrowCursor);
        update();
        return;
    }

    if (m_selecting && event->button() == Qt::LeftButton && m_selectionShape != SelectionShape::Polygon) {
        m_selEnd = event->pos();
        if (m_selectionShape == SelectionShape::Lasso) m_outline << m_selEnd;
        finishSelection();
    }
    m_mousePressed = false;
    m_activeButton = Qt::NoButton;
    setCursor(m_measureMode ? Qt::CrossCursor : Qt::ArrowCursor);
}

void PointCloudView::leaveEvent(QEvent *event)
{
    if (!m_measureMode) setCursor(Qt::ArrowCursor);
    if (m_crossSectionState.hoverHandle != PointCloudCrossSection::HandleType::None) {
        m_crossSectionState.hoverHandle = PointCloudCrossSection::HandleType::None;
        update();
    }
    QOpenGLWidget::leaveEvent(event);
}

void PointCloudView::wheelEvent(QWheelEvent *event)
{
    if (m_selecting) return;
    if (m_projectionMode == ProjectionMode::Flight) {
        if (m_flightTimer.isActive()) advanceFlight();
        const float steps = event->angleDelta().y() / 120.0f;
        m_flightSpeed = std::clamp(m_flightSpeed * std::pow(1.25f, steps), 0.1f, 100.0f);
        m_flightSpeedHint.start();
        event->accept();
        update();
        return;
    }
    const float maxDistance = maximumCameraDistance();
    if (m_projectionMode == ProjectionMode::SlamPoseFollow) {
        const float factor = std::clamp(1.0f - event->angleDelta().y() * 0.001f, 0.1f, 10.0f);
        m_slamFollowDistanceM = std::clamp(m_slamFollowDistanceM * factor,
                                          kSlamFollowMinDistanceM,
                                          maxDistance);
        update();
        event->accept();
        return;
    }
    const float factor = 1.0f - event->angleDelta().y() * 0.001f; // 每格约 1.5% 的比例变化
    m_distance = std::clamp(m_distance * factor, 0.1f, maxDistance);
    update();
}

void PointCloudView::dragEnterEvent(QDragEnterEvent* event)
{
    if (!event) {
        return;
    }

    if (!supportedPlaybackDropFiles(event->mimeData()).isEmpty()) {
        event->acceptProposedAction();
    }
}

void PointCloudView::dropEvent(QDropEvent* event)
{
    if (!event) {
        return;
    }

    const QStringList files = supportedPlaybackDropFiles(event->mimeData());
    if (files.isEmpty()) {
        return;
    }

    event->acceptProposedAction();
    for (const QString& file : files) {
        emit lvx2FileDropped(file);
    }
}

void PointCloudView::uploadPointCloudPoints(QVector<PointCloudPoint>&& points)
{
    QMutexLocker locker(&m_pointsMutex);
    destroyPointCloudSegments();
    m_points = std::move(points);
    m_selectedPoints.clear();
    m_selectionPointCount = 0;
    m_pointCloudGpuUploadPending = true;
    update();
}

void PointCloudView::SegmentRange::transform(const QMatrix4x4& matrix)
{
    SegmentBounds::transform(matrix);
    for (auto& chunk : chunks) chunk.transform(matrix);
}

void PointCloudView::SegmentBounds::transform(const QMatrix4x4& matrix)
{
    worldCenter = matrix.map(center);
    for (int i = 0; i < 3; ++i)
        worldExtent[i] = std::abs(matrix(i, 0)) * extent.x() +
                         std::abs(matrix(i, 1)) * extent.y() +
                         std::abs(matrix(i, 2)) * extent.z();
}

void PointCloudView::uploadPointCloudSegment(PointCloudSegment& segment)
{
    struct Vertex { float x, y, z, r, g, b, slot; };
    struct PaletteVertex { float x, y, z; quint8 index, slot; quint16 padding; };
    const auto points = segment.localPoints();
    const int count = int(points.size());
    if (!count) return;

    // Store an index only when the original RGB can be recovered exactly.
    // Distance gradients, noise highlights and arbitrary colors can use full RGB.
    const bool colorByTag = m_legendMode == PointCloudColorizer::kColorByTag;
    bool indexed = m_legendMode == 0 || colorByTag;
    QVector3D lo(points[0].x, points[0].y, points[0].z), hi = lo;
    for (const auto& p : points) {
        lo.setX(std::min(lo.x(), p.x)); hi.setX(std::max(hi.x(), p.x));
        lo.setY(std::min(lo.y(), p.y)); hi.setY(std::max(hi.y(), p.y));
        lo.setZ(std::min(lo.z(), p.z)); hi.setZ(std::max(hi.z(), p.z));
        if (indexed) {
            auto& entry = m_segmentPalette[colorByTag ? p.tag : p.reflectivity];
            if (!entry.w()) {
                entry = QVector4D(p.r, p.g, p.b, 1.f);
                m_segmentPaletteDirty = true;
            } else {
                indexed = entry.x() == p.r && entry.y() == p.g && entry.z() == p.b;
            }
        }
    }
    const int stride = indexed ? sizeof(PaletteVertex) : sizeof(Vertex);
    if (m_segmentBatches.empty() || m_segmentBatches.back()->indexedColor != indexed ||
        m_segmentBatches.back()->slotsUsed == int(m_segmentBatches.back()->transforms.size()) ||
        m_segmentBatches.back()->capacity - m_segmentBatches.back()->end < count) {
        auto batch = std::make_unique<SegmentBatch>();
        batch->indexedColor = indexed;
        batch->capacity = std::max(count, std::clamp(count * 32, 16384, 262144));
        batch->vao.create();
        batch->vao.bind();
        batch->vbo.create();
        batch->vbo.bind();
        batch->vbo.setUsagePattern(QOpenGLBuffer::StaticDraw);
        batch->vbo.allocate(batch->capacity * stride);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, nullptr);
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, indexed ? 1 : 3, indexed ? GL_UNSIGNED_BYTE : GL_FLOAT,
                              GL_FALSE, stride, reinterpret_cast<void*>(offsetof(Vertex, r)));
        glEnableVertexAttribArray(3);
        const auto slotOffset = indexed ? offsetof(PaletteVertex, slot) : offsetof(Vertex, slot);
        glVertexAttribPointer(3, 1, indexed ? GL_UNSIGNED_BYTE : GL_FLOAT,
                              GL_FALSE, stride, reinterpret_cast<void*>(slotOffset));
        batch->vao.release();
        m_segmentBatches.push_back(std::move(batch));
    }
    auto& batch = *m_segmentBatches.back();
    segment.batch = &batch;
    segment.first = batch.end;
    segment.slot = batch.slotsUsed++;
    batch.end += count;
    batch.transforms[segment.slot] = segment.correction;
    batch.corrected |= !segment.correction.isIdentity();
    auto& range = batch.ranges[segment.slot];
    range.id = segment.id;
    range.end = batch.end;
    range.center = (hi + lo) * 0.5f;
    range.extent = (hi - lo) * 0.5f;
    // Keep the original order. Consecutive returns from a moving scanner
    // usually have much tighter bounds than an entire 100 ms scan.
    constexpr int chunkSize = SegmentRange::chunkSize;
    if (count > chunkSize) {
        range.chunks.reserve((count + chunkSize - 1) / chunkSize);
        for (int i = 0; i < count; i += chunkSize) {
            QVector3D a(points[i].x, points[i].y, points[i].z), b = a;
            const int stop = std::min(count, i + chunkSize);
            for (int j = i + 1; j < stop; ++j) {
                const auto& p = points[j];
                a.setX(std::min(a.x(), p.x)); b.setX(std::max(b.x(), p.x));
                a.setY(std::min(a.y(), p.y)); b.setY(std::max(b.y(), p.y));
                a.setZ(std::min(a.z(), p.z)); b.setZ(std::max(b.z(), p.z));
            }
            range.chunks.push_back({(b + a) * 0.5f, (b - a) * 0.5f});
        }
    }
    range.transform(segment.correction);

    // Appends never overwrite a previously submitted range of this buffer.
    batch.vbo.bind();
    if (indexed) {
        QVector<PaletteVertex> vertices;
        vertices.reserve(count);
        for (const auto& p : points)
            vertices.push_back({p.x, p.y, p.z, colorByTag ? p.tag : p.reflectivity, quint8(segment.slot), 0});
        batch.vbo.write(segment.first * stride, vertices.constData(), count * stride);
    } else {
        QVector<Vertex> vertices;
        vertices.reserve(count);
        for (const auto& p : points)
            vertices.push_back({p.x, p.y, p.z, p.r, p.g, p.b, float(segment.slot)});
        batch.vbo.write(segment.first * stride, vertices.constData(), count * stride);
    }
    batch.vbo.release();
    if (segment.source) segment.points = {};
}

void PointCloudView::drawPointCloudSegments(bool edlActive)
{
    const QSize size = edlActive ? m_edlRenderer->framebufferSize() : QSize();
    const bool stationary = edlActive && m_historyView == m_modelView &&
                            m_historyProjection == m_projection && size == m_historySize;
    m_historyView = m_modelView;
    m_historyProjection = m_projection;
    m_historySize = size;
    const bool useCache = stationary && m_pointOpacity == 1.f && m_segmentBatches.size() >= 4;
    if (!useCache) m_historyLastId = 0;
    bool caching = false;

    if (m_segmentPaletteDirty) {
        glActiveTexture(GL_TEXTURE0);
        if (!m_segmentPaletteTexture) glGenTextures(1, &m_segmentPaletteTexture);
        glBindTexture(GL_TEXTURE_2D, m_segmentPaletteTexture);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA32F, 256, 1, 0, GL_RGBA, GL_FLOAT, m_segmentPalette.data());
        m_segmentPaletteDirty = false;
    } else if (m_segmentPaletteTexture) {
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, m_segmentPaletteTexture);
    }

    // Test the support point of the transformed scan bounds against each
    // clip plane. Keep boundary scans and preserve the original depth tie order.
    const auto clip = m_projection * m_modelView;
    QVector4D planes[6];
    for (int i = 0; i < 3; ++i) {
        planes[2*i] = clip.row(3) + clip.row(i);
        planes[2*i+1] = clip.row(3) - clip.row(i);
    }
    enum Visibility { Outside, Partial, Inside };
    auto visibility = [&](const SegmentBounds& r) {
        Visibility result = Inside;
        for (const auto& plane : planes) {
            const QVector3D n = plane.toVector3D();
            const float radius = std::abs(n.x()) * r.worldExtent.x() +
                                 std::abs(n.y()) * r.worldExtent.y() +
                                 std::abs(n.z()) * r.worldExtent.z();
            const float distance = QVector3D::dotProduct(n, r.worldCenter) + plane.w();
            if (distance + radius < -0.001f) return Outside;
            if (distance < radius) result = Partial;
        }
        return result;
    };
    QVarLengthArray<GLint, 512> starts;
    QVarLengthArray<GLsizei, 512> counts;
    bool correcting = false, indexed = false;
    for (const auto& batch : m_segmentBatches) {
        if (useCache && batch == m_segmentBatches[1]) {
            caching = m_edlRenderer->beginPointHistory(m_historyLastId != 0);
            if (!caching) m_historyLastId = 0;
        }
        if (caching && batch->ranges[batch->slotsUsed - 1].id <= m_historyLastId) continue;
        starts.clear();
        counts.clear();
        auto submit = [&](int first, int end) {
            if (!starts.isEmpty() && starts.back() + counts.back() == first) {
                counts.back() += end - first;
            } else {
                starts.append(first);
                counts.append(end - first);
            }
        };
        int start = batch->first;
        for (int i = 0; i < batch->slotsUsed; ++i) {
            const auto& r = batch->ranges[i];
            if (r.end <= start) continue;
            if (!caching || r.id > m_historyLastId) {
                const auto state = visibility(r);
                if (state == Partial && !r.chunks.isEmpty()) {
                    int first = start;
                    for (const auto& chunk : r.chunks) {
                        const int end = std::min(first + SegmentRange::chunkSize, r.end);
                        if (visibility(chunk) != Outside) submit(first, end);
                        first = end;
                    }
                } else if (state != Outside) {
                    submit(start, r.end);
                }
            }
            start = r.end;
        }
        if (starts.isEmpty()) continue;
        if (correcting != batch->corrected) {
            correcting = batch->corrected;
            m_program->setUniformValue("uCorrectSegments", int(correcting));
        }
        if (indexed != batch->indexedColor) {
            indexed = batch->indexedColor;
            m_program->setUniformValue("uIndexedColor", int(indexed));
        }
        if (correcting)
            m_program->setUniformValueArray("uCorrections[0]", batch->transforms.data(), batch->slotsUsed);
        batch->vao.bind();
        if (starts.size() == 1) glDrawArrays(GL_POINTS, starts[0], counts[0]);
        else glMultiDrawArrays(GL_POINTS, starts.constData(), counts.constData(), int(starts.size()));
    }
    glBindVertexArray(0);
    if (correcting) m_program->setUniformValue("uCorrectSegments", 0);
    if (indexed) m_program->setUniformValue("uIndexedColor", 0);
    if (m_segmentPaletteTexture) glBindTexture(GL_TEXTURE_2D, 0);
    if (caching) {
        m_historyLastId = m_pointCloudSegments.back()->id;
        m_edlRenderer->endPointHistory();
        m_program->bind();
    }
}

void PointCloudView::queuePointCloudSegmentClip(PointCloudSegment& segment)
{
    segment.clipUploadPending = true;
    m_segmentOverlayUploadPending = true;
    m_pointCloudGpuUploadPending = true;
}

void PointCloudView::queuePointCloudSegmentSelection(PointCloudSegment& segment)
{
    segment.selectionUploadPending = true;
    m_segmentOverlayUploadPending = true;
    m_pointCloudGpuUploadPending = true;
}

void PointCloudView::uploadSelectionPoints(QVector<PointCloudPoint>&& points)
{
    m_selectedPoints = std::move(points);
    m_pointCloudGpuUploadPending = true;
    update();
}

void PointCloudView::syncPendingPointCloudBuffers()
{
    if (!m_pointCloudGpuUploadPending || !m_program || !context()) {
        return;
    }

    bool synced = true;
    {
        QMutexLocker locker(&m_pointsMutex);
        if (!m_points.isEmpty() || m_pointCloudBufferCapacityBytes > 0) {
            int pointCount = m_points.size();
            synced = uploadPointCloudBuffer(this,
                                            m_program,
                                            m_points,
                                            m_vbo,
                                            m_vao,
                                            m_pointCloudBufferCapacityBytes,
                                            pointCount) && synced;
        }
        // Appending scans only touches the uncommitted tail. Recoloring explicitly
        // invalidates the entire range. Clipping and selection have independent buffers.
        if (!m_firstPendingSegment && !m_segmentBatches.empty()) {
            // Recoloring can switch between palette and arbitrary RGB. Rebuild
            // the compact GPU layout without changing CPU point order.
            m_historyLastId = 0;
            m_segmentBatches.clear();
            m_segmentPalette = {};
            for (auto& segment : m_pointCloudSegments) segment->batch = nullptr;
        }
        while (m_firstPendingSegment < m_pointCloudSegments.size())
            uploadPointCloudSegment(*m_pointCloudSegments[m_firstPendingSegment++]);
        if (m_segmentOverlayUploadPending) {
            m_segmentOverlayUploadPending = false;
            for (auto& segment : m_pointCloudSegments) {
                if (segment->clipUploadPending) {
                    segment->clipUploadPending = !uploadPointCloudBuffer(
                        this, m_program, segment->clippedPoints, segment->clippedVbo,
                        segment->clippedVao, segment->clippedBufferCapacityBytes,
                        segment->clippedPointCount);
                }
                if (segment->selectionUploadPending) {
                    auto overlay = segment->selectedPoints;
                    for (auto& p : overlay) {
                        p.r = 1.f;
                        p.g = p.b = 0.f;
                    }
                    segment->selectionUploadPending = !uploadPointCloudBuffer(
                        this, m_program, overlay, segment->selectedVbo,
                        segment->selectedVao, segment->selectedBufferCapacityBytes,
                        segment->selectedPointCount);
                }
                m_segmentOverlayUploadPending |= segment->selectionUploadPending || segment->clipUploadPending;
            }
            synced = synced && !m_segmentOverlayUploadPending;
        }
    }

    if (!m_selectedPoints.isEmpty() || m_selectionBufferCapacityBytes > 0) {
        QVector<PointCloudPoint> overlayPoints = m_selectedPoints;
        for (PointCloudPoint& point : overlayPoints) {
            point.r = 1.0f;
            point.g = 0.0f;
            point.b = 0.0f;
        }
        synced = uploadPointCloudBuffer(this,
                                        m_program,
                                        overlayPoints,
                                        m_selectionVbo,
                                        m_selectionVao,
                                        m_selectionBufferCapacityBytes,
                                        m_selectionPointCount) && synced;
    }

    m_pointCloudGpuUploadPending = !synced;
}

void PointCloudView::destroyPointCloudSegments()
{
    if (m_pointCloudSegments.empty()) {
        return;
    }

    ScopedOpenGLContext current(this);
    for (std::unique_ptr<PointCloudSegment>& segment : m_pointCloudSegments) {
        if (!segment) {
            continue;
        }
        if (segment->clippedVbo.isCreated()) {
            segment->clippedVbo.destroy();
        }
        if (segment->clippedVao.isCreated()) {
            segment->clippedVao.destroy();
        }
        clearSegmentSelectionBuffers(*segment);
    }
    m_historyLastId = 0;
    m_segmentPalette = {};
    m_pointCloudSegments.clear();
    m_segmentBatches.clear();
    m_firstPendingSegment = 0;
    m_segmentOverlayUploadPending = false;
}

void PointCloudView::clearSegmentSelectionBuffers(PointCloudSegment& segment)
{
    segment.selectedPoints.clear();
    segment.selectionUploadPending = false;
    segment.selectedPointCount = 0;
    segment.selectedBufferCapacityBytes = 0;
    if (segment.selectedVbo.isCreated() || segment.selectedVao.isCreated()) {
        ScopedOpenGLContext current(this);
        if (segment.selectedVbo.isCreated()) {
            segment.selectedVbo.destroy();
        }
        if (segment.selectedVao.isCreated()) {
            segment.selectedVao.destroy();
        }
    }
}

void PointCloudView::clearSelectionCaches()
{
    uploadSelectionPoints(QVector<PointCloudPoint>());
    for (std::unique_ptr<PointCloudSegment>& segment : m_pointCloudSegments) {
        if (segment) {
            clearSegmentSelectionBuffers(*segment);
        }
    }
}

void PointCloudView::clearPointCloudSegments()
{
    QMutexLocker locker(&m_pointsMutex);
    ++m_crossSectionClipGeneration;
    ++m_selectionGeneration;
    m_points.clear();
    m_selectedPoints.clear();
    m_selectionPointCount = 0;
    m_selectionBufferCapacityBytes = 0;
    destroyPointCloudSegments();
    if (m_vbo.isCreated()) {
        ScopedOpenGLContext current(this);
        m_vbo.bind();
        m_vbo.allocate(0);
        m_pointCloudBufferCapacityBytes = 0;
        m_vbo.release();
    }
    if (m_selectionVbo.isCreated() || m_selectionVao.isCreated()) {
        ScopedOpenGLContext current(this);
        if (m_selectionVbo.isCreated()) {
            m_selectionVbo.destroy();
        }
        if (m_selectionVao.isCreated()) {
            m_selectionVao.destroy();
        }
    }
    update();
}

QVector<PointCloudPoint> PointCloudView::PointCloudSegment::localPoints() const
{
    return source && points.isEmpty() ? source() : points;
}

QVector<PointCloudPoint> PointCloudView::PointCloudSegment::worldPoints() const
{
    auto result = localPoints();
    if (correction.isIdentity()) return result;
    for (auto& p : result) {
        const auto world = correction.map(QVector3D(p.x, p.y, p.z));
        p.x = world.x(); p.y = world.y(); p.z = world.z();
    }
    return result;
}

void PointCloudView::setPointCloudSegmentTransforms(const QVector<QMatrix4x4>& transforms)
{
    {
        QMutexLocker locker(&m_pointsMutex);
        m_historyLastId = 0;
        Q_ASSERT(transforms.size() == int(m_pointCloudSegments.size()));
        for (int i = 0; i < transforms.size(); ++i) {
            auto& segment = *m_pointCloudSegments[i];
            segment.correction = transforms.at(i);
            if (segment.batch) {
                segment.batch->transforms[segment.slot] = segment.correction;
                segment.batch->ranges[segment.slot].transform(segment.correction);
                segment.batch->corrected = true;
            }
        }
    }
    if (m_crossSectionState.enabled) requestCrossSectionClip(true);
    else if (m_selectionLocked) requestSelectionUpdate();
    update();
}

void PointCloudView::appendPointCloudSegment(QVector<PointCloudPoint>&& points, const QMatrix4x4& correction,
                                             SegmentSource source)
{
    quint64 segmentId = 0;
    QVector<PointCloudPoint> segmentPointsSnapshot;
    const bool crossSectionEnabled = m_crossSectionState.enabled && m_crossSectionState.initialized;
    const bool selectionEnabled = m_selectionLocked && m_selectionRegion.valid;
    {
        QMutexLocker locker(&m_pointsMutex);
        m_points.clear();
        auto segment = std::make_unique<PointCloudSegment>();
        segment->id = m_nextPointCloudSegmentId++;
        segment->pointCount = points.size();
        segment->source = std::move(source);
        segment->points = std::move(points);
        m_pointCloudGpuUploadPending = true;
        segmentId = segment->id;
        segment->correction = correction;
        if (crossSectionEnabled || selectionEnabled)
            segmentPointsSnapshot = segment->worldPoints();
        m_pointCloudSegments.push_back(std::move(segment));
    }
    if (crossSectionEnabled) {
        startCrossSectionSegmentClipJob(segmentId, segmentPointsSnapshot);
    } else if (selectionEnabled) {
        startSelectionSegmentJob(segmentId, segmentPointsSnapshot);
    }
    update();
}

void PointCloudView::removeFirstPointCloudSegment()
{
    int clippedPointCount = 0;
    int sourcePointCount = 0;
    const bool crossSectionEnabled = m_crossSectionState.enabled && m_crossSectionState.initialized;
    const bool selectionEnabled = m_selectionLocked && m_selectionRegion.valid;
    {
        QMutexLocker locker(&m_pointsMutex);
        if (m_pointCloudSegments.empty()) {
            return;
        }

        std::unique_ptr<PointCloudSegment>& segment = m_pointCloudSegments.front();
        if (segment) {
            if (auto* batch = segment->batch) {
                batch->first = segment->first + int(segment->pointCount);
                if (batch->first == batch->end) {
                    m_historyLastId = 0;
                    ScopedOpenGLContext current(this);
                    m_segmentBatches.pop_front();
                }
            }
            ScopedOpenGLContext current(segment->clippedVbo.isCreated() || segment->selectedVbo.isCreated()
                                            ? this : nullptr);
            if (segment->clippedVbo.isCreated()) {
                segment->clippedVbo.destroy();
            }
            if (segment->clippedVao.isCreated()) {
                segment->clippedVao.destroy();
            }
            clearSegmentSelectionBuffers(*segment);
        }
        m_pointCloudSegments.pop_front();
        if (m_firstPendingSegment) --m_firstPendingSegment;
        if (crossSectionEnabled) {
            for (const std::unique_ptr<PointCloudSegment>& currentSegment : m_pointCloudSegments) {
                if (!currentSegment) {
                    continue;
                }
                sourcePointCount += currentSegment->pointCount;
                clippedPointCount += currentSegment->clippedPoints.size();
            }
        }
    }
    if (crossSectionEnabled) {
        emit crossSectionChanged(clippedPointCount, sourcePointCount);
    }
    if (selectionEnabled) {
        requestSelectionPublish();
    }
    update();
}

int PointCloudView::pointCloudSegmentCount() const
{
    QMutexLocker locker(const_cast<QMutex*>(&m_pointsMutex));
    return int(m_pointCloudSegments.size());
}

QVector<PointCloudPoint> PointCloudView::currentPoints() const
{
    QVector<PointCloudPoint> points;
    QMutexLocker locker(const_cast<QMutex*>(&m_pointsMutex));
    qsizetype pointCount = m_points.size();
    for (const std::unique_ptr<PointCloudSegment>& segment : m_pointCloudSegments) {
        if (segment) {
            pointCount += segment->pointCount;
        }
    }
    points.reserve(pointCount);
    points += m_points;
    for (const std::unique_ptr<PointCloudSegment>& segment : m_pointCloudSegments) {
        if (segment) {
            points += segment->worldPoints();
        }
    }
    return points;
}

QVector<PointCloudPoint> PointCloudView::currentCrossSectionPoints() const
{
    QVector<PointCloudPoint> points;
    QMutexLocker locker(const_cast<QMutex*>(&m_pointsMutex));
    if (m_crossSectionState.enabled && m_crossSectionState.initialized && !m_pointCloudSegments.empty()) {
        qsizetype pointCount = 0;
        for (const std::unique_ptr<PointCloudSegment>& segment : m_pointCloudSegments) {
            if (segment) {
                pointCount += segment->clippedPoints.size();
            }
        }
        points.reserve(pointCount);
        for (const std::unique_ptr<PointCloudSegment>& segment : m_pointCloudSegments) {
            if (segment) {
                points += segment->clippedPoints;
            }
        }
        return points;
    }
    return m_crossSectionState.clippedPoints;
}

bool PointCloudView::pointCloudSegmentSourceBounds(QVector3D& minPoint, QVector3D& maxPoint) const
{
    QMutexLocker locker(const_cast<QMutex*>(&m_pointsMutex));
    bool hasPoint = false;
    auto includePoint = [&](const PointCloudPoint& point) {
        const QVector3D current(point.x, point.y, point.z);
        if (!hasPoint) {
            minPoint = current;
            maxPoint = current;
            hasPoint = true;
        } else {
            minPoint.setX(std::min(minPoint.x(), current.x()));
            minPoint.setY(std::min(minPoint.y(), current.y()));
            minPoint.setZ(std::min(minPoint.z(), current.z()));
            maxPoint.setX(std::max(maxPoint.x(), current.x()));
            maxPoint.setY(std::max(maxPoint.y(), current.y()));
            maxPoint.setZ(std::max(maxPoint.z(), current.z()));
        }
    };

    for (const std::unique_ptr<PointCloudSegment>& segment : m_pointCloudSegments) {
        if (!segment) {
            continue;
        }
        for (const PointCloudPoint& point : segment->worldPoints()) {
            includePoint(point);
        }
    }
    return hasPoint;
}

void PointCloudView::forEachDisplayedPoint(const std::function<bool(const PointCloudPoint&)>& visitor) const
{
    QMutexLocker locker(const_cast<QMutex*>(&m_pointsMutex));
    for (const PointCloudPoint& point : m_points) {
        if (!visitor(point)) {
            return;
        }
    }
    for (const std::unique_ptr<PointCloudSegment>& segment : m_pointCloudSegments) {
        if (!segment) {
            continue;
        }
        const QVector<PointCloudPoint>& points =
            (m_crossSectionState.enabled && m_crossSectionState.initialized)
                ? segment->clippedPoints
                : segment->worldPoints();
        for (const PointCloudPoint& point : points) {
            if (!visitor(point)) {
                return;
            }
        }
    }
}

void PointCloudView::uploadCrossSectionLines(const QVector<PointCloudCrossSection::ColoredVertex>& vertices)
{
    m_crossSectionVertexCount = vertices.size();
    if (!m_crossSectionVbo.isCreated()) {
        return;
    }
    ScopedOpenGLContext current(this);
    m_crossSectionVbo.bind();
    m_crossSectionVbo.allocate(vertices.constData(), static_cast<int>(vertices.size() * qsizetype(sizeof(PointCloudCrossSection::ColoredVertex))));
    m_crossSectionVbo.release();
}

void PointCloudView::uploadCrossSectionTriangles(const QVector<PointCloudCrossSection::ColoredVertex>& vertices)
{
    m_crossSectionTriangleVertexCount = vertices.size();
    if (!m_crossSectionTriangleVbo.isCreated()) {
        return;
    }
    ScopedOpenGLContext current(this);
    m_crossSectionTriangleVbo.bind();
    m_crossSectionTriangleVbo.allocate(vertices.constData(), static_cast<int>(vertices.size() * qsizetype(sizeof(PointCloudCrossSection::ColoredVertex))));
    m_crossSectionTriangleVbo.release();
}

void PointCloudView::uploadStlModelVertices()
{
    if (!m_stlModelVbo.isCreated()) {
        return;
    }
    ScopedOpenGLContext current(this);
    m_stlModelVbo.bind();
    m_stlModelVbo.allocate(m_stlModelVertices.constData(), static_cast<int>(m_stlModelVertices.size() * qsizetype(sizeof(StlRenderVertex))));
    m_stlModelVbo.release();
}

PointCloudCrossSection::Camera PointCloudView::crossSectionCamera() const
{
    return PointCloudCrossSection::Camera{m_modelView, m_projection, QSize(width(), height())};
}

void PointCloudView::requestCrossSectionClip(bool immediate)
{
    if (!m_crossSectionState.enabled || !m_crossSectionState.initialized) {
        return;
    }
    if (immediate) {
        if (m_crossSectionClipDebounceTimer) {
            m_crossSectionClipDebounceTimer->stop();
        }
        if (m_crossSectionClipRunning) {
            m_crossSectionClipPending = true;
            return;
        }
        ++m_crossSectionClipGeneration;
        startCrossSectionClipJob();
    } else if (m_crossSectionClipRunning) {
        m_crossSectionClipPending = true;
    } else {
        ++m_crossSectionClipGeneration;
        startCrossSectionClipJob();
    }
}

void PointCloudView::startCrossSectionClipJob()
{
    if (!m_crossSectionState.enabled || !m_crossSectionState.initialized) {
        return;
    }
    if (m_crossSectionClipRunning) {
        m_crossSectionClipPending = true;
        return;
    }

    QVector<SegmentPointSnapshot> snapshots;
    const quint64 generation = m_crossSectionClipGeneration;
    const PointCloudCrossSection::State state = m_crossSectionState;
    {
        QMutexLocker locker(&m_pointsMutex);
        snapshots.reserve(int(m_pointCloudSegments.size()));
        for (const std::unique_ptr<PointCloudSegment>& segment : m_pointCloudSegments) {
            if (!segment) {
                continue;
            }
            snapshots.push_back(SegmentPointSnapshot{segment->id, false, segment->worldPoints()});
        }
    }

    if (snapshots.isEmpty()) {
        if (state.sourcePoints.isEmpty() &&
            !m_slamRenderSnapshot.worldFrameVertices.isEmpty()) {
            m_slamRenderUploadPending = true;
            m_slamVoxelClipUploadPending = true;
            emit crossSectionChanged(
                clippedSlamWorldFramePointCount(m_slamRenderSnapshot, state),
                m_slamRenderSnapshot.worldFrameVertices.size());
            update();
            return;
        }
        if (state.sourcePoints.isEmpty()) {
            PointCloudCrossSection::updateClip(m_crossSectionState);
            uploadPointCloudPoints(QVector<PointCloudPoint>(m_crossSectionState.clippedPoints));
            emit crossSectionChanged(m_crossSectionState.clippedPoints.size(), m_crossSectionState.sourcePoints.size());
            return;
        }
        snapshots.push_back(SegmentPointSnapshot{0, true, state.sourcePoints});
    }

    m_crossSectionClipRunning = true;
    m_crossSectionClipPending = false;
    m_crossSectionClipRemaining = snapshots.size();
    const QPointer<PointCloudView> guard(this);
    for (const SegmentPointSnapshot& snapshot : snapshots) {
        QtConcurrent::run([guard, generation, state, snapshot]() mutable {
            ClipSegmentResult segmentResult{
                snapshot.segmentId,
                snapshot.singleBuffer,
                PointCloudCrossSection::clip(snapshot.points, state)
            };
            if (!guard) {
                return;
            }
            QMetaObject::invokeMethod(guard.data(), [guard, generation, segmentResult = std::move(segmentResult)]() mutable {
                if (!guard) {
                    return;
                }

                PointCloudView* view = guard.data();
                const bool stale = generation != view->m_crossSectionClipGeneration ||
                                   !view->m_crossSectionState.enabled ||
                                   !view->m_crossSectionState.initialized;

                QVector<PointCloudPoint> selectionSnapshot;
                quint64 appliedSegmentId = 0;
                if (!stale) {
                    if (segmentResult.singleBuffer) {
                        QVector<PointCloudPoint> clippedPoints = std::move(segmentResult.clippedPoints);
                        view->m_crossSectionState.clippedPoints = clippedPoints;
                        view->uploadPointCloudPoints(std::move(clippedPoints));
                    } else {
                        QMutexLocker locker(&view->m_pointsMutex);
                        for (std::unique_ptr<PointCloudSegment>& segment : view->m_pointCloudSegments) {
                            if (!segment || segment->id != segmentResult.segmentId) {
                                continue;
                            }
                            segment->clippedPoints = std::move(segmentResult.clippedPoints);
                            selectionSnapshot = segment->clippedPoints;
                            appliedSegmentId = segment->id;
                            view->queuePointCloudSegmentClip(*segment);
                            break;
                        }
                        view->m_crossSectionState.sourcePoints.clear();
                        view->m_crossSectionState.clippedPoints.clear();
                    }
                    view->update();
                    if (appliedSegmentId != 0 && view->m_selectionLocked && view->m_selectionRegion.valid) {
                        view->startSelectionSegmentJob(appliedSegmentId, selectionSnapshot);
                    }
                }

                --view->m_crossSectionClipRemaining;
                if (view->m_crossSectionClipRemaining > 0) {
                    return;
                }

                int clippedPointCount = 0;
                int sourcePointCount = 0;
                if (!view->m_pointCloudSegments.empty()) {
                    QMutexLocker locker(&view->m_pointsMutex);
                    for (const std::unique_ptr<PointCloudSegment>& segment : view->m_pointCloudSegments) {
                        if (!segment) {
                            continue;
                        }
                        sourcePointCount += segment->pointCount;
                        clippedPointCount += segment->clippedPoints.size();
                    }
                } else {
                    sourcePointCount = view->m_crossSectionState.sourcePoints.size();
                    clippedPointCount = view->m_crossSectionState.clippedPoints.size();
                }

                const bool restart = view->m_crossSectionClipPending ||
                                     generation != view->m_crossSectionClipGeneration;
                view->m_crossSectionClipRunning = false;
                view->m_crossSectionClipPending = false;
                emit view->crossSectionChanged(clippedPointCount, sourcePointCount);
                if (view->m_selectionLocked && view->m_selectionRegion.valid && !restart) {
                    view->requestSelectionUpdate();
                }
                if (restart && view->m_crossSectionState.enabled && view->m_crossSectionState.initialized) {
                    view->startCrossSectionClipJob();
                }
            }, Qt::QueuedConnection);
        });
    }
}

void PointCloudView::startCrossSectionSegmentClipJob(quint64 segmentId, const QVector<PointCloudPoint>& points)
{
    if (!m_crossSectionState.enabled || !m_crossSectionState.initialized || segmentId == 0) {
        return;
    }
    const quint64 generation = m_crossSectionClipGeneration;
    const PointCloudCrossSection::State state = m_crossSectionState;
    const QPointer<PointCloudView> guard(this);
    QtConcurrent::run([guard, generation, segmentId, state, points]() mutable {
        ClipJobResult result;
        result.generation = generation;
        result.fullWindow = false;
        result.segments.push_back(ClipSegmentResult{segmentId, false, PointCloudCrossSection::clip(points, state)});
        if (!guard) {
            return;
        }
        QMetaObject::invokeMethod(guard.data(), [guard, result = std::move(result)]() mutable {
            if (!guard) {
                return;
            }
            PointCloudView* view = guard.data();
            if (result.generation != view->m_crossSectionClipGeneration ||
                !view->m_crossSectionState.enabled ||
                !view->m_crossSectionState.initialized ||
                result.segments.isEmpty()) {
                return;
            }

            QVector<PointCloudPoint> selectionSnapshot;
            quint64 appliedSegmentId = 0;
            int clippedPointCount = 0;
            int sourcePointCount = 0;
            {
                QMutexLocker locker(&view->m_pointsMutex);
                const ClipSegmentResult& segmentResult = result.segments.first();
                for (std::unique_ptr<PointCloudSegment>& segment : view->m_pointCloudSegments) {
                    if (!segment || segment->id != segmentResult.segmentId) {
                        continue;
                    }
                    segment->clippedPoints = segmentResult.clippedPoints;
                    selectionSnapshot = segment->clippedPoints;
                    appliedSegmentId = segment->id;
                    view->queuePointCloudSegmentClip(*segment);
                    break;
                }
                for (const std::unique_ptr<PointCloudSegment>& segment : view->m_pointCloudSegments) {
                    if (!segment) {
                        continue;
                    }
                    sourcePointCount += segment->pointCount;
                    clippedPointCount += segment->clippedPoints.size();
                }
            }
            emit view->crossSectionChanged(clippedPointCount, sourcePointCount);
            view->update();
            if (appliedSegmentId != 0 && view->m_selectionLocked && view->m_selectionRegion.valid) {
                view->startSelectionSegmentJob(appliedSegmentId, selectionSnapshot);
            }
        }, Qt::QueuedConnection);
    });
}

void PointCloudView::updateCrossSectionPointCloud()
{
    requestCrossSectionClip(true);
}

void PointCloudView::finishSelection()
{
    m_selecting = false;
    setMouseTracking(false);
    if (m_selectionShape == SelectionShape::Rectangle || m_outline.size() >= 3)
        updateSelectionRegion(m_selectionRect());
    update();
}

void PointCloudView::updateSelectionRegion(const QRect& rect)
{
    auto& region = m_selectionRegion;
    region.rect = rect.intersected(this->rect());
    if (region.rect.isEmpty()) return;
    region.valid = true;
    region.mvp = m_projection * m_modelView;
    region.viewportW = width();
    region.viewportH = height();
    if (m_selectionShape != SelectionShape::Rectangle) {
        region.edges.resize(region.rect.height());
        QPoint previous = m_outline.last();
        for (const auto& vertex : m_outline) {
            const int first = std::max(region.rect.top(), std::min(previous.y(), vertex.y()));
            const int end = std::min(region.rect.bottom() + 1, std::max(previous.y(), vertex.y()));
            for (int y = first; y < end; ++y)
                region.edges[y - region.rect.top()].append(QLineF(previous, vertex));
            previous = vertex;
        }
    }
    m_selectionLocked = true;
    requestSelectionUpdate();
}

void PointCloudView::requestSelectionUpdate()
{
    if (!m_selectionLocked || !m_selectionRegion.valid) {
        ++m_selectionGeneration;
        {
            QMutexLocker locker(&m_pointsMutex);
            clearSelectionCaches();
        }
        emit selectionPointsReady({}, 0);
        update();
        return;
    }

    if (m_selectionJobRunning) {
        m_selectionJobPending = true;
        return;
    }

    ++m_selectionGeneration;
    startSelectionJob();
}

void PointCloudView::startSelectionJob()
{
    if (!m_selectionLocked || !m_selectionRegion.valid) {
        return;
    }
    if (m_selectionJobRunning) {
        m_selectionJobPending = true;
        return;
    }

    QVector<SegmentPointSnapshot> snapshots;
    const quint64 generation = m_selectionGeneration;
    const SelectionRegion region = m_selectionRegion;
    {
        QMutexLocker locker(&m_pointsMutex);
        if (!m_points.isEmpty()) {
            snapshots.push_back(SegmentPointSnapshot{0, true, m_points});
        }
        snapshots.reserve(snapshots.size() + int(m_pointCloudSegments.size()));
        for (const std::unique_ptr<PointCloudSegment>& segment : m_pointCloudSegments) {
            if (!segment) {
                continue;
            }
            const QVector<PointCloudPoint>& displayedPoints =
                (m_crossSectionState.enabled && m_crossSectionState.initialized)
                    ? segment->clippedPoints
                    : segment->worldPoints();
            snapshots.push_back(SegmentPointSnapshot{segment->id, false, displayedPoints});
        }
    }

    if (snapshots.isEmpty()) {
        {
            QMutexLocker locker(&m_pointsMutex);
            clearSelectionCaches();
        }
        emit selectionPointsReady({}, 0);
        update();
        return;
    }

    m_selectionJobRunning = true;
    m_selectionJobPending = false;
    m_selectionJobRemaining = snapshots.size();
    const QPointer<PointCloudView> guard(this);
    for (const SegmentPointSnapshot& snapshot : snapshots) {
        QtConcurrent::run([guard, generation, region, snapshot]() mutable {
            SelectionSegmentResult result{
                snapshot.segmentId,
                snapshot.singleBuffer,
                selectPointsInRegion(snapshot.points, region)
            };
            if (!guard) {
                return;
            }
            QMetaObject::invokeMethod(guard.data(), [guard, generation, result = std::move(result)]() mutable {
                if (!guard) {
                    return;
                }
                PointCloudView* view = guard.data();
                const bool stale = generation != view->m_selectionGeneration ||
                                   !view->m_selectionLocked ||
                                   !view->m_selectionRegion.valid;
                if (!stale) {
                    {
                        QMutexLocker locker(&view->m_pointsMutex);
                        if (result.singleBuffer) {
                            view->uploadSelectionPoints(std::move(result.selectedPoints));
                        } else {
                            for (std::unique_ptr<PointCloudSegment>& segment : view->m_pointCloudSegments) {
                                if (!segment || segment->id != result.segmentId) {
                                    continue;
                                }
                                segment->selectedPoints = std::move(result.selectedPoints);
                                view->queuePointCloudSegmentSelection(*segment);
                                break;
                            }
                        }
                    }
                    view->update();
                }

                --view->m_selectionJobRemaining;
                if (view->m_selectionJobRemaining > 0) {
                    return;
                }

                const bool restart = view->m_selectionJobPending ||
                                     generation != view->m_selectionGeneration;
                view->m_selectionJobRunning = false;
                view->m_selectionJobPending = false;
                if (generation == view->m_selectionGeneration &&
                    view->m_selectionLocked &&
                    view->m_selectionRegion.valid) {
                    view->requestSelectionPublish();
                }
                if (restart && view->m_selectionLocked && view->m_selectionRegion.valid) {
                    view->startSelectionJob();
                }
            }, Qt::QueuedConnection);
        });
    }
}

void PointCloudView::startSelectionSegmentJob(quint64 segmentId, const QVector<PointCloudPoint>& points)
{
    if (!m_selectionLocked || !m_selectionRegion.valid || segmentId == 0) {
        return;
    }
    const quint64 generation = m_selectionGeneration;
    const SelectionRegion region = m_selectionRegion;
    const QPointer<PointCloudView> guard(this);
    QtConcurrent::run([guard, generation, segmentId, region, points]() mutable {
        SelectionSegmentResult result{segmentId, false, selectPointsInRegion(points, region)};
        if (!guard) {
            return;
        }
        QMetaObject::invokeMethod(guard.data(), [guard, generation, result = std::move(result)]() mutable {
            if (!guard) {
                return;
            }
            PointCloudView* view = guard.data();
            if (generation != view->m_selectionGeneration ||
                !view->m_selectionLocked ||
                !view->m_selectionRegion.valid) {
                return;
            }
            {
                QMutexLocker locker(&view->m_pointsMutex);
                for (std::unique_ptr<PointCloudSegment>& segment : view->m_pointCloudSegments) {
                    if (!segment || segment->id != result.segmentId) {
                        continue;
                    }
                    segment->selectedPoints = std::move(result.selectedPoints);
                    view->queuePointCloudSegmentSelection(*segment);
                    break;
                }
            }
            view->requestSelectionPublish();
            view->update();
        }, Qt::QueuedConnection);
    });
}

void PointCloudView::requestSelectionPublish()
{
    if (!m_selectionLocked || !m_selectionRegion.valid) {
        return;
    }
    if (m_selectionPublishRunning) {
        m_selectionPublishPending = true;
        return;
    }
    startSelectionPublishJob();
}

void PointCloudView::startSelectionPublishJob()
{
    if (!m_selectionLocked || !m_selectionRegion.valid) {
        return;
    }
    if (m_selectionPublishRunning) {
        m_selectionPublishPending = true;
        return;
    }

    QVector<QVector<PointCloudPoint>> selectedSnapshots;
    const quint64 generation = m_selectionGeneration;
    {
        QMutexLocker locker(&m_pointsMutex);
        if (!m_selectedPoints.isEmpty()) {
            selectedSnapshots.push_back(m_selectedPoints);
        }
        selectedSnapshots.reserve(selectedSnapshots.size() + int(m_pointCloudSegments.size()));
        for (const std::unique_ptr<PointCloudSegment>& segment : m_pointCloudSegments) {
            if (segment && !segment->selectedPoints.isEmpty()) {
                selectedSnapshots.push_back(segment->selectedPoints);
            }
        }
    }

    m_selectionPublishRunning = true;
    m_selectionPublishPending = false;
    const QPointer<PointCloudView> guard(this);
    QtConcurrent::run([guard, generation, selectedSnapshots = std::move(selectedSnapshots)]() mutable {
        SelectionPublishResult result;
        result.generation = generation;
        qsizetype totalCount = 0;
        for (const QVector<PointCloudPoint>& selectedPoints : selectedSnapshots) {
            totalCount += selectedPoints.size();
        }
        result.points.reserve(totalCount);
        for (const QVector<PointCloudPoint>& selectedPoints : selectedSnapshots) {
            result.points += selectedPoints;
        }
        result.zeroPointCount = zeroPointCount(result.points);
        if (!guard) {
            return;
        }
        QMetaObject::invokeMethod(guard.data(), [guard, result = std::move(result)]() mutable {
            if (!guard) {
                return;
            }
            PointCloudView* view = guard.data();
            const bool stale = result.generation != view->m_selectionGeneration ||
                               !view->m_selectionLocked ||
                               !view->m_selectionRegion.valid;
            if (!stale) {
                emit view->selectionPointsReady(std::move(result.points), result.zeroPointCount);
            }

            const bool restart = view->m_selectionPublishPending ||
                                 result.generation != view->m_selectionGeneration;
            view->m_selectionPublishRunning = false;
            view->m_selectionPublishPending = false;
            if (restart && view->m_selectionLocked && view->m_selectionRegion.valid) {
                view->startSelectionPublishJob();
            }
        }, Qt::QueuedConnection);
    });
}

void PointCloudView::updatePointCloud(const PointCloudFrame& frame)
{
    if (m_crossSectionState.enabled) {
        m_crossSectionState.sourcePoints = frame.points;
        m_crossSectionState.clippedPoints.clear();
        requestCrossSectionClip(true);
        return;
    }
    uploadPointCloudPoints(QVector<PointCloudPoint>(frame.points));
    if (m_selectionLocked && m_selectionRegion.valid) {
        requestSelectionUpdate();
    }
}

void PointCloudView::updatePointCloud(PointCloudFrame&& frame)
{
    if (m_crossSectionState.enabled) {
        m_crossSectionState.sourcePoints = std::move(frame.points);
        m_crossSectionState.clippedPoints.clear();
        requestCrossSectionClip(true);
        return;
    }
    uploadPointCloudPoints(std::move(frame.points));
    if (m_selectionLocked && m_selectionRegion.valid) {
        requestSelectionUpdate();
    }
}

void PointCloudView::recolorCurrentPointCloud(const std::function<void(QVector<PointCloudPoint>&)>& colorize)
{
    if (m_crossSectionState.enabled && pointCloudSegmentCount() > 0) {
        {
            QMutexLocker locker(&m_pointsMutex);
            for (std::unique_ptr<PointCloudSegment>& segment : m_pointCloudSegments) {
                if (!segment) {
                    continue;
                }
                if (segment->source) {
                    segment->points = segment->localPoints();
                    segment->source = {};
                }
                colorize(segment->points);
                m_firstPendingSegment = 0;
                m_pointCloudGpuUploadPending = true;
                segment->clippedPoints.clear();
                segment->clippedPointCount = 0;
                clearSegmentSelectionBuffers(*segment);
            }
        }
        requestCrossSectionClip(true);
        update();
        return;
    }

    if (m_crossSectionState.enabled) {
        colorize(m_crossSectionState.sourcePoints);
        m_crossSectionState.clippedPoints.clear();
        requestCrossSectionClip(true);
        return;
    }

    if (pointCloudSegmentCount() > 0) {
        const bool selectionNeedsUpdate = m_selectionLocked && m_selectionRegion.valid;
        {
            QMutexLocker locker(&m_pointsMutex);
            for (std::unique_ptr<PointCloudSegment>& segment : m_pointCloudSegments) {
                if (!segment) {
                    continue;
                }
                if (segment->source) {
                    segment->points = segment->localPoints();
                    segment->source = {};
                }
                colorize(segment->points);
                m_firstPendingSegment = 0;
                m_pointCloudGpuUploadPending = true;
                if (selectionNeedsUpdate) {
                    segment->selectedPoints.clear();
                    segment->selectedPointCount = 0;
                }
            }
        }
        if (selectionNeedsUpdate) {
            requestSelectionUpdate();
        }
        update();
        return;
    }

    QVector<PointCloudPoint> points;
    {
        QMutexLocker locker(&m_pointsMutex);
        points = m_points;
    }
    colorize(points);
    uploadPointCloudPoints(std::move(points));
    if (m_selectionLocked && m_selectionRegion.valid) {
        requestSelectionUpdate();
    }
}

void PointCloudView::clearPointCloud()
{
    uploadPointCloudPoints(QVector<PointCloudPoint>());
    m_crossSectionState = PointCloudCrossSection::State();
    ++m_crossSectionClipGeneration;
    clearSelectionRegion();
    if (!m_measurement.points.isEmpty()) {
        m_measurement.points.clear();
        emit measurementUpdated();
    }
    printf("PointCloudView: cleared all points\n");
}

void PointCloudView::resetView()
{
    m_orientation = QQuaternion::fromAxisAndAngle(QVector3D(1, 0, 0), -45.0f)
                * QQuaternion::fromAxisAndAngle(QVector3D(0, 0, 1), 90.0f);
    m_target = QVector3D(0, 0, 0);
    m_distance = std::min(kDefaultCameraDistance, maximumCameraDistance());
    syncViewerPositionFromOrbit();
    update();
}

void PointCloudView::setPointSize(float sizePixels)
{
    m_historyLastId = 0;
    m_pointSize = qBound(1.0f, sizePixels, 10.0f);
    update();
}

void PointCloudView::setPointOpacity(float opacity)
{
    m_historyLastId = 0;
    m_pointOpacity = opacity;
    update();
}

void PointCloudView::setBackgroundColors(const QColor& topColor, const QColor& bottomColor)
{
    m_historyLastId = 0;
    m_backgroundTopColor = topColor;
    m_backgroundBottomColor = bottomColor;
    update();
}

void PointCloudView::setProjectionMode(ProjectionMode mode)
{
    if (m_projectionMode == mode) {
        return;
    }
    if (mode == ProjectionMode::Flight) {
        syncViewerPositionFromOrbit();
        m_flightSpeedHint.start();
    } else if (m_projectionMode == ProjectionMode::Flight) {
        stopFlight();
        syncOrbitTargetFromViewer();
    }
    m_projectionMode = mode;
    m_gridZoomDistance = -1.0f;
    if (mode == ProjectionMode::SlamPoseFollow && m_slamFollowPoseValid) {
        m_slamFollowPosition = m_slamFollowTargetPosition;
        m_slamFollowOrientation = m_slamFollowTargetOrientation;
        m_slamFollowSmoothingTimer->stop();
        m_slamFollowSmoothingClock.invalidate();
    } else if (mode != ProjectionMode::SlamPoseFollow) {
        m_slamFollowSmoothingTimer->stop();
        m_slamFollowSmoothingClock.invalidate();
    }
    update();
}

void PointCloudView::setLegend(int mode,
                               float minVal,
                               float maxVal,
                               bool visible,
                               const QVector<QColor>& lineColors,
                               const QVector<int>& lineNumbers,
                               const QVector<QColor>& gradientColors)
{
    if (mode != m_legendMode || minVal != m_legendMin || maxVal != m_legendMax ||
        (mode == 2 && gradientColors != m_legendGradientColors)) m_historyLastId = 0;
    m_legendMode = mode;
    m_legendMin = minVal;
    m_legendMax = maxVal;
    m_legendVisible = visible;
    m_lineLegendColors = lineColors;
    m_lineLegendNumbers = lineNumbers;
    m_legendGradientColors = gradientColors;
    update();
}

void PointCloudView::setTopDownView()
{
    setViewPreset(ViewPreset::Top);
}

void PointCloudView::setViewPreset(ViewPreset preset)
{
    const QQuaternion qFront = QQuaternion::fromAxisAndAngle(QVector3D(0, 1, 0), -90.0f)  // 再绕Y轴-90°
                         * QQuaternion::fromAxisAndAngle(QVector3D(1, 0, 0), -90.0f); // 先绕X轴-90°
    const QQuaternion qBack = QQuaternion::fromAxisAndAngle(QVector3D(0, 1, 0), 90.0f)  // 再绕Y轴90°
                         * QQuaternion::fromAxisAndAngle(QVector3D(1, 0, 0), -90.0f); // 先绕X轴-90°
    const QQuaternion qLeft = QQuaternion::fromAxisAndAngle(QVector3D(0, 1, 0), -180.0f)  // 再绕Y轴-180°
                         * QQuaternion::fromAxisAndAngle(QVector3D(1, 0, 0), -90.0f); // 先绕X轴-90°
    const QQuaternion qRight = QQuaternion::fromAxisAndAngle(QVector3D(1, 0, 0), -90.0f); // 绕X轴-90°
    const QQuaternion qTop = QQuaternion::fromAxisAndAngle(QVector3D(0, 0, 1), 90.0f); // 绕Z轴90°
    const QQuaternion qWorld = QQuaternion();

    switch (preset) {
    case ViewPreset::World:
        m_orientation = qWorld;
        break;
    case ViewPreset::Front:
        m_orientation = qFront;
        break;
    case ViewPreset::Back:
        m_orientation = qBack;
        break;
    case ViewPreset::Left:
        m_orientation = qLeft;
        break;
    case ViewPreset::Right:
        m_orientation = qRight;
        break;
    case ViewPreset::Top:
        m_orientation = qTop;
        break;
    case ViewPreset::PlanarProjection:
        // View the XY plane with +X pointing left and +Y pointing up.
        m_orientation = QQuaternion::fromAxisAndAngle(QVector3D(0, 1, 0), 180.0f);
        break;
    }
    m_target = QVector3D(0, 0, 0);
    m_distance = std::min(kDefaultCameraDistance, maximumCameraDistance());
    syncViewerPositionFromOrbit();
    update();
}

void PointCloudView::clearSelectionRegion()
{
    if (m_selecting) m_mousePressed = false;
    m_selecting = false;
    setMouseTracking(false);
    m_outline.clear();
    m_selStart = m_selEnd = QPoint();
    m_selectionLocked = false;
    m_selectionRegion = SelectionRegion();
    requestSelectionUpdate();
}

void PointCloudView::setSelectionShape(SelectionShape shape)
{
    if (m_selectionShape == shape) return;
    m_selectionShape = shape;
    clearSelectionRegion();
}

void PointCloudView::setSelectionModeEnabled(bool enabled)
{
    m_selectionModeEnabled = enabled;
    if (!enabled) clearSelectionRegion();
}

void PointCloudView::keyPressEvent(QKeyEvent* event)
{
    if (handleFlightKey(event, true)) return;
    if (event->key() == Qt::Key_Escape && m_selectionModeEnabled) {
        clearSelectionRegion();
    } else if (event->key() == Qt::Key_Escape && m_measureMode) {
        m_measureClickPending = false;
        m_measurement.points.clear();
        emit measurementUpdated();
        update();
    } else if (m_selecting && m_selectionShape == SelectionShape::Polygon &&
               (event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter)) {
        finishSelection();
    } else {
        QOpenGLWidget::keyPressEvent(event);
    }
}

void PointCloudView::keyReleaseEvent(QKeyEvent* event)
{
    if (!handleFlightKey(event, false)) QOpenGLWidget::keyReleaseEvent(event);
}

void PointCloudView::setCrossSectionModeEnabled(bool enabled)
{
    if (m_crossSectionState.enabled == enabled) {
        return;
    }

    ++m_crossSectionClipGeneration;
    if (m_crossSectionClipDebounceTimer) {
        m_crossSectionClipDebounceTimer->stop();
    }

    if (enabled) {
        if (pointCloudSegmentCount() > 0) {
            QVector3D minPoint;
            QVector3D maxPoint;
            if (!pointCloudSegmentSourceBounds(minPoint, maxPoint)) {
                m_crossSectionState.enabled = false;
                emit crossSectionChanged(0, 0);
                return;
            }
            PointCloudCrossSection::initializeBoxFromBounds(m_crossSectionState, minPoint, maxPoint);
            updateCrossSectionPointCloud();
            return;
        }

        QVector<PointCloudPoint> sourcePoints = currentPoints();
        if (sourcePoints.isEmpty()) {
            QVector3D minPoint;
            QVector3D maxPoint;
            if (!slamWorldFrameBounds(m_slamRenderSnapshot, minPoint, maxPoint)) {
                m_crossSectionState.enabled = false;
                emit crossSectionChanged(0, 0);
                return;
            }
            PointCloudCrossSection::initializeBoxFromBounds(m_crossSectionState, minPoint, maxPoint);
            m_slamRenderUploadPending = true;
            m_slamVoxelClipUploadPending = true;
            emit crossSectionChanged(m_slamRenderSnapshot.worldFrameVertices.size(),
                                     m_slamRenderSnapshot.worldFrameVertices.size());
            update();
            return;
        }
        if (!PointCloudCrossSection::initializeBox(m_crossSectionState, sourcePoints)) {
            m_crossSectionState.enabled = false;
            emit crossSectionChanged(0, 0);
            return;
        }
        uploadPointCloudPoints(QVector<PointCloudPoint>(m_crossSectionState.clippedPoints));
        emit crossSectionChanged(m_crossSectionState.clippedPoints.size(), m_crossSectionState.sourcePoints.size());
        update();
        return;
    }

    if (pointCloudSegmentCount() > 0) {
        int sourcePointCount = 0;
        {
            QMutexLocker locker(&m_pointsMutex);
            ScopedOpenGLContext current(this);
            for (std::unique_ptr<PointCloudSegment>& segment : m_pointCloudSegments) {
                if (!segment) {
                    continue;
                }
                sourcePointCount += segment->pointCount;
                segment->clippedPoints.clear();
                segment->clippedPointCount = 0;
                segment->clippedBufferCapacityBytes = 0;
                if (segment->clippedVbo.isCreated()) {
                    segment->clippedVbo.destroy();
                }
                if (segment->clippedVao.isCreated()) {
                    segment->clippedVao.destroy();
                }
            }
        }
        m_crossSectionState = PointCloudCrossSection::State();
        emit crossSectionChanged(sourcePointCount, sourcePointCount);
        if (m_selectionLocked && m_selectionRegion.valid) {
            requestSelectionUpdate();
        }
        update();
        return;
    }

    if (m_crossSectionState.sourcePoints.isEmpty() &&
        !m_slamRenderSnapshot.worldFrameVertices.isEmpty()) {
        const int pointCount = m_slamRenderSnapshot.worldFrameVertices.size();
        m_crossSectionState = PointCloudCrossSection::State();
        m_slamRenderUploadPending = true;
        m_slamVoxelClipUploadPending = true;
        emit crossSectionChanged(pointCount, pointCount);
        update();
        return;
    }

    QVector<PointCloudPoint> restored = std::move(m_crossSectionState.sourcePoints);
    const int restoredCount = restored.size();
    m_crossSectionState = PointCloudCrossSection::State();
    uploadPointCloudPoints(std::move(restored));
    emit crossSectionChanged(restoredCount, restoredCount);
    if (m_selectionLocked && m_selectionRegion.valid) {
        requestSelectionUpdate();
    }
}

void PointCloudView::resetCrossSectionBoxToCurrentCloud()
{
    if (!m_crossSectionState.enabled) {
        return;
    }
    if (pointCloudSegmentCount() > 0) {
        QVector3D minPoint;
        QVector3D maxPoint;
        if (!pointCloudSegmentSourceBounds(minPoint, maxPoint)) {
            emit crossSectionChanged(0, 0);
            return;
        }
        PointCloudCrossSection::initializeBoxFromBounds(m_crossSectionState, minPoint, maxPoint);
        updateCrossSectionPointCloud();
        return;
    }
    if (m_crossSectionState.sourcePoints.isEmpty()) {
        QVector3D minPoint;
        QVector3D maxPoint;
        if (!slamWorldFrameBounds(m_slamRenderSnapshot, minPoint, maxPoint)) {
            emit crossSectionChanged(0, 0);
            return;
        }
        PointCloudCrossSection::initializeBoxFromBounds(m_crossSectionState, minPoint, maxPoint);
        m_slamRenderUploadPending = true;
        m_slamVoxelClipUploadPending = true;
        emit crossSectionChanged(m_slamRenderSnapshot.worldFrameVertices.size(),
                                 m_slamRenderSnapshot.worldFrameVertices.size());
        update();
        return;
    }
    PointCloudCrossSection::initializeBox(m_crossSectionState, m_crossSectionState.sourcePoints);
    updateCrossSectionPointCloud();
}

void PointCloudView::setCrossSectionControlsVisible(bool visible)
{
    PointCloudCrossSection::setControlsVisible(m_crossSectionState, visible);
    update();
}

void PointCloudView::setStlModelMesh(const StlModel::Mesh& mesh,
                                     bool sourceXReversed,
                                     float sourceUnitToMeters)
{
    StlModelInstance instance;
    instance.mesh = mesh;
    instance.worldFromDevice.setToIdentity();
    instance.sourceXReversed = sourceXReversed;
    instance.sourceUnitToMeters = sourceUnitToMeters;
    setStlModelInstances({instance});
}

void PointCloudView::setStlModelInstances(const QVector<StlModelInstance>& instances)
{
    m_stlModelInstances = instances;
    m_stlModelVisible = !m_stlModelInstances.isEmpty();
    rebuildStlModelVertices();
    uploadStlModelVertices();
    update();
}

void PointCloudView::setStlModelInstanceVisible(uint32_t deviceId, bool visible)
{
    for (StlModelInstance& instance : m_stlModelInstances) {
        if (instance.deviceId == deviceId) {
            instance.visible = visible;
            break;
        }
    }
    rebuildStlModelVertices();
    uploadStlModelVertices();
    update();
}

void PointCloudView::rebuildStlModelVertices()
{
    m_stlModelVertices.clear();
    for (const StlModelInstance& instance : m_stlModelInstances) {
        if (!instance.visible) {
            continue;
        }
        QVector<StlRenderVertex> vertices = transformDeviceModelVertices(
            instance.mesh.triangles,
            instance.sourceXReversed,
            instance.sourceUnitToMeters);
        QMatrix4x4 worldFromModel = instance.worldFromDevice;
        worldFromModel.rotate(instance.modelYawAlignmentDegrees, QVector3D(0.0f, 0.0f, 1.0f));
        applyDeviceModelPose(vertices, worldFromModel);
        m_stlModelVertices += vertices;
    }
}

void PointCloudView::setStlModelVisible(bool visible)
{
    m_stlModelVisible = visible && hasStlModel();
    update();
}

QVector<PointCloudPoint> PointCloudView::pointsInRect(const QRect& rect, int maxPoints)
{
    QVector<PointCloudPoint> result;
    if (rect.isEmpty()) return result;
    QMatrix4x4 mvp = m_projection * m_modelView;
    result.reserve(std::min(maxPoints, 4096));
    forEachDisplayedPoint([&](const PointCloudPoint& p) {
        QVector4D hp(p.x, p.y, p.z, 1.0f);
        ProjectedScreenPoint projected;
        if (!projectVisiblePointToScreen(hp, mvp, width(), height(), projected)) {
            return true;
        }
        if (rect.contains(QPoint(int(projected.x), int(projected.y)))) {
            result.push_back(p);
            if (result.size() >= maxPoints) {
                return false;
            }
        }
        return true;
    });
    return result;
}

QVector<PointCloudPoint> PointCloudView::pointsInAabb(const QVector3D& min, const QVector3D& max, int maxPoints)
{
    QVector<PointCloudPoint> result;
    result.reserve(std::min(maxPoints, 4096));
    forEachDisplayedPoint([&](const PointCloudPoint& p) {
        if (p.x >= min.x() && p.x <= max.x() &&
            p.y >= min.y() && p.y <= max.y() &&
            p.z >= min.z() && p.z <= max.z()) {
            result.push_back(p);
            if (result.size() >= maxPoints) {
                return false;
            }
        }
        return true;
    });
    return result;
}

QVector<PointCloudPoint> PointCloudView::pointsInPersistSelection(int maxPoints)
{
    QVector<PointCloudPoint> result;
    if (!m_selectionLocked) return result;
    result.reserve(std::min(maxPoints, 4096));
    forEachDisplayedPoint([&](const PointCloudPoint& p) {
        if (containsSelectionPoint(p, m_selectionRegion)) {
            result.push_back(p);
            if (result.size() >= maxPoints) {
                return false;
            }
        }
        return true;
    });
    return result;
} 
