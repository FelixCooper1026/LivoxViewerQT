#include "AngleSpacingDialog.h"
#include "DialogWindowUtils.h"

#include <QAbstractItemView>
#include <QApplication>
#include <QCheckBox>
#include <QButtonGroup>
#include <QGridLayout>
#include <QRadioButton>
#include <QSettings>
#include <QDesktopServices>
#include <QDebug>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QCoreApplication>
#include <QLabel>
#include <QLineEdit>
#include <QProcess>
#include <QProcessEnvironment>
#include <QProgressBar>
#include <QPushButton>
#include <QScrollArea>
#include <QSet>
#include <QSpinBox>
#include <QStandardPaths>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QToolButton>
#include <QUrl>
#include <QUuid>
#include <QVBoxLayout>
#include <algorithm>
#include <memory>

#ifdef Q_OS_WIN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace {

QString binName(const QString& name)
{
#ifdef Q_OS_WIN
    return name + QStringLiteral(".exe");
#else
    return name;
#endif
}

class AngleSpacingDialog final : public QDialog
{
public:
    AngleSpacingDialog(QWidget* owner, const QString& source) : QDialog(owner)
    {
        setObjectName(QStringLiteral("AngleSpacingDialog"));
        setAttribute(Qt::WA_DeleteOnClose);
        setWindowTitle(QStringLiteral("角度分辨率分析"));
        DialogWindowUtils::enableTopLevelWindowControls(this);
        setMinimumWidth(680);
        resize(780, 670);
        setStyleSheet(QStringLiteral(
            "QLabel#analysisHint { color: palette(mid); }"
            "QPushButton#analysisStart:enabled { background: palette(highlight);"
            " color: palette(highlighted-text); border: 1px solid palette(highlight);"
            " border-radius: 4px; padding: 5px 14px; }"));

        auto* layout = new QVBoxLayout(this);
        layout->setContentsMargins(16, 14, 16, 14);
        layout->setSpacing(10);

        config = new QGroupBox(QStringLiteral("录制文件与分析参数"), this);
        auto* form = new QFormLayout(config);
        input = new QLineEdit(config);
        input->setObjectName(QStringLiteral("analysisInput"));
        input->setPlaceholderText(QStringLiteral("选择一个离线录制文件"));
        form->addRow(QStringLiteral("输入文件"), pathRow(input, [this] {
            const auto path = QFileDialog::getOpenFileName(this, QStringLiteral("选择录制文件"),
                QFileInfo(input->text()).absolutePath(),
                QStringLiteral("录制文件 (*.pcap *.pcapng *.cap *.lvx *.lvx2 *.bag *.db3 *.mcap *.yaml *.csv *.lva)"));
            if (!path.isEmpty()) setSource(path);
        }));
        const auto defaultOutput = QDir(QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation))
            .filePath(QStringLiteral("LivoxViewerQT/AngleSpacing"));
        QSettings settings(QStringLiteral("Livox"), QStringLiteral("LivoxViewerQT"));
        destination = new QLineEdit(QDir::toNativeSeparators(
            settings.value(QStringLiteral("AngleSpacing/outputDirectory"), defaultOutput).toString()), config);
        destination->setObjectName(QStringLiteral("analysisDestination"));
        form->addRow(QStringLiteral("输出位置"), pathRow(destination, [this] {
            const auto path = QFileDialog::getExistingDirectory(this, QStringLiteral("选择输出位置"), destination->text());
            if (!path.isEmpty()) {
                destination->setText(QDir::toNativeSeparators(path));
                rememberDestination(path);
            }
        }));
        auto* methods = new QWidget(config);
        auto* methodLayout = new QHBoxLayout(methods);
        methodLayout->setContentsMargins(0, 0, 0, 0);
        exact = new QRadioButton(QStringLiteral("按点时间戳"), methods);
        whole = new QRadioButton(QStringLiteral("按完整录制帧"), methods);
        exact->setObjectName(QStringLiteral("analysisExact"));
        whole->setObjectName(QStringLiteral("analysisWhole"));
        auto* group = new QButtonGroup(methods);
        group->addButton(exact);
        group->addButton(whole);
        exact->setChecked(true);
        methodLayout->addWidget(exact);
        methodLayout->addWidget(whole);
        methodLayout->addStretch();
        form->addRow(QStringLiteral("分析方式"), methods);
        auto* presets = new QWidget(config);
        auto* presetLayout = new QGridLayout(presets);
        presetLayout->setContentsMargins(0, 0, 0, 0);
        int index = 0;
        for (const int ms : {100, 200, 300, 400, 500, 1000, 2000, 3000}) {
            auto* box = new QCheckBox(QStringLiteral("%1 ms").arg(ms), presets);
            box->setProperty("durationMs", ms);
            box->setChecked(ms <= 300 || ms == 1000);
            presetLayout->addWidget(box, index / 4, index % 4);
            durationPresets.append(box);
            ++index;
        }
        form->addRow(QStringLiteral("积分时间"), presets);
        customWindows = new QLineEdit(config);
        customWindows->setObjectName(QStringLiteral("analysisCustomWindows"));
        customWindows->setPlaceholderText(QStringLiteral("选填，例如 150, 750（可用逗号分隔）"));
        form->addRow(QStringLiteral("自定义（ms）"), customWindows);
        hint = new QLabel(config);
        hint->setObjectName(QStringLiteral("analysisHint"));
        hint->setWordWrap(true);
        form->addRow(QString(), hint);
        layout->addWidget(config);

        advancedButton = new QToolButton(this);
        advancedButton->setText(QStringLiteral("高级设置"));
        advancedButton->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
        advancedButton->setArrowType(Qt::RightArrow);
        advancedButton->setCheckable(true);
        layout->addWidget(advancedButton, 0, Qt::AlignLeft);

        advanced = new QWidget(this);
        auto* advancedForm = new QFormLayout(advanced);
        advancedForm->setContentsMargins(12, 0, 12, 0);
        grid = number(.01, 10, .1, QStringLiteral(" °"));
        coverage = number(.01, 30, .75, QStringLiteral(" °"));
        azCenter = number(-180, 180, 0, QStringLiteral(" °"));
        azSpan = number(.1, 360, 360, QStringLiteral(" °"));
        elMin = number(-90, 90, -10.5, QStringLiteral(" °"));
        elMax = number(-90, 90, 35, QStringLiteral(" °"));
        minRange = number(0, 10000, .1, QStringLiteral(" m"));
        maxRange = number(.01, 10000, 500, QStringLiteral(" m"));
        starts = integer(1, 100, 1);
        stride = integer(1, 600000, 300);
        strideLabel = new QLabel(QStringLiteral("起点步长（ms）"), advanced);
        topic = new QLineEdit(advanced);
        topic->setPlaceholderText(QStringLiteral("自动选择点云话题"));
        const auto pair = [this](QWidget* first, QWidget* second) {
            auto* row = new QWidget(advanced);
            auto* box = new QHBoxLayout(row);
            box->setContentsMargins(0,0,0,0);
            box->addWidget(first);
            box->addWidget(second);
            return row;
        };
        advancedForm->addRow(QStringLiteral("网格步长 / 覆盖阈值"), pair(grid, coverage));
        advancedForm->addRow(QStringLiteral("方位角中心 / 跨度"), pair(azCenter, azSpan));
        auto* elevation = new QCheckBox(QStringLiteral("自定义俯仰范围"), advanced);
        manualElevation = elevation;
        auto* limits = pair(elMin, elMax);
        limits->setEnabled(false);
        advancedForm->addRow(elevation, limits);
        connect(elevation, &QCheckBox::toggled, limits, &QWidget::setEnabled);
        advancedForm->addRow(QStringLiteral("最小 / 最大测距"), pair(minRange, maxRange));
        advancedForm->addRow(QStringLiteral("采样起点数"), starts);
        advancedForm->addRow(strideLabel, stride);
        advancedForm->addRow(QStringLiteral("ROS 点云话题"), topic);
        auto* advancedScroll = new QScrollArea(this);
        advancedScroll->setFrameShape(QFrame::NoFrame);
        advancedScroll->setWidgetResizable(true);
        advancedScroll->setMaximumHeight(244);
        advancedScroll->setWidget(advanced);
        advancedScroll->hide();
        layout->addWidget(advancedScroll);
        connect(advancedButton, &QToolButton::toggled, this, [this, advancedScroll](bool expanded) {
            advancedScroll->setVisible(expanded);
            advancedButton->setArrowType(expanded ? Qt::DownArrow : Qt::RightArrow);
            if (expanded) resize(qMax(width(), 780), qMax(height(), sizeHint().height()));
        });

        auto* resultBox = new QGroupBox(QStringLiteral("分析结果"), this);
        auto* resultLayout = new QVBoxLayout(resultBox);
        result = new QTableWidget(0, 6, resultBox);
        result->setObjectName(QStringLiteral("analysisResult"));
        result->setHorizontalHeaderLabels({QStringLiteral("积分时间"), QStringLiteral("水平 P50"),
            QStringLiteral("水平 P95"), QStringLiteral("垂直 P50"), QStringLiteral("垂直 P95"),
            QStringLiteral("有效覆盖率")});
        result->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        result->verticalHeader()->hide();
        result->setEditTriggers(QAbstractItemView::NoEditTriggers);
        result->setSelectionBehavior(QAbstractItemView::SelectRows);
        result->setAlternatingRowColors(true);
        resultLayout->addWidget(result);
        layout->addWidget(resultBox, 1);

        status = new QLabel(QStringLiteral("选择录制文件后开始分析。"), this);
        status->setObjectName(QStringLiteral("analysisStatus"));
        status->setTextFormat(Qt::PlainText);
        status->setWordWrap(true);
        status->setTextInteractionFlags(Qt::TextSelectableByMouse);
        layout->addWidget(status);
        progress = new QProgressBar(this);
        progress->setTextVisible(false);
        progress->setRange(0,0);
        progress->hide();
        layout->addWidget(progress);

        auto* buttons = new QDialogButtonBox(this);
        openReport = buttons->addButton(QStringLiteral("打开 HTML 报告"), QDialogButtonBox::ActionRole);
        openFolder = buttons->addButton(QStringLiteral("打开输出目录"), QDialogButtonBox::ActionRole);
        run = buttons->addButton(QStringLiteral("开始分析"), QDialogButtonBox::AcceptRole);
        run->setObjectName(QStringLiteral("analysisStart"));
        run->setDefault(true);
        stop = buttons->addButton(QStringLiteral("取消分析"), QDialogButtonBox::ActionRole);
        stop->setObjectName(QStringLiteral("analysisCancel"));
        auto* close = buttons->addButton(QDialogButtonBox::Close);
        close->setText(QStringLiteral("关闭"));
        openReport->setEnabled(false);
        openFolder->setEnabled(false);
        stop->setEnabled(false);
        layout->addWidget(buttons);

        connect(close, &QPushButton::clicked, this, &QDialog::reject);
        connect(run, &QPushButton::clicked, this, [this] { start(); });
        connect(stop, &QPushButton::clicked, this, [this] {
            cancelled = true;
            stop->setEnabled(false);
            status->setText(QStringLiteral("正在取消…"));
            process.kill();
        });
        connect(openReport, &QPushButton::clicked, this, [this] { openPath(QDir(out).filePath(QStringLiteral("analysis_report_zh.html"))); });
        connect(openFolder, &QPushButton::clicked, this, [this] { openPath(out); });
        connect(input, &QLineEdit::editingFinished, this, [this] { refreshInputMode(); });
        connect(whole, &QRadioButton::toggled, this, [this] { updateMode(); });
#ifdef Q_OS_WIN
        process.setCreateProcessArgumentsModifier([](QProcess::CreateProcessArguments* args) {
            args->flags |= CREATE_NO_WINDOW;
        });
#endif
        connect(&process, &QProcess::readyReadStandardOutput, this, [this] { readOutput(); });
        connect(&process, &QProcess::readyReadStandardError, this, [this] {
            appendLog(process.readAllStandardError());
        });
        connect(&process, &QProcess::errorOccurred, this, [this](QProcess::ProcessError error) {
            if (error == QProcess::FailedToStart)
                fail(QStringLiteral("无法启动分析组件。请检查安装是否完整。"));
        });
        connect(&process, &QProcess::finished, this, [this](int exitCode, QProcess::ExitStatus exitStatus) {
            readOutput();
            appendLog(process.readAllStandardError());
            if (cancelled) {
                finish(QStringLiteral("分析已取消。"));
            } else if (exitCode != 0 || exitStatus != QProcess::NormalExit) {
                fail(stage == Stage::Read ? QStringLiteral("读取录制文件失败。") : QStringLiteral("角度分析失败。"));
            } else if (stage == Stage::Read) {
                launchCompute();
            } else if (stage == Stage::Compute) {
                if (loadResults()) {
                    finish(QStringLiteral("分析完成。可打开 HTML 报告查看图表。"));
                } else {
                    fail(QStringLiteral("无法读取汇总结果。"));
                }
            }
        });
        setSource(source);
    }

    ~AngleSpacingDialog() override
    {
        process.disconnect(this);
        if (process.state() != QProcess::NotRunning) {
            process.kill();
            process.waitForFinished(1000);
        }
    }

    void setSource(const QString& source)
    {
        if (!source.isEmpty()) input->setText(QDir::toNativeSeparators(source));
        refreshInputMode();
    }

private:
    enum class Stage { Idle, Read, Compute };
    void openPath(const QString& path)
    {
        if (!QDesktopServices::openUrl(QUrl::fromLocalFile(path)))
            status->setText(QStringLiteral("无法打开：%1").arg(QDir::toNativeSeparators(path)));
    }

    template<class Browse>
    QWidget* pathRow(QLineEdit* field, Browse browse)
    {
        auto* row = new QWidget(config);
        auto* controls = new QHBoxLayout(row);
        controls->setContentsMargins(0,0,0,0);
        auto* button = new QPushButton(QStringLiteral("浏览…"), row);
        controls->addWidget(field, 1);
        controls->addWidget(button);
        connect(button, &QPushButton::clicked, this, browse);
        return row;
    }

    QDoubleSpinBox* number(double lower, double upper, double value, const QString& suffix)
    {
        auto* field = new QDoubleSpinBox(advanced);
        field->setDecimals(3);
        field->setRange(lower, upper);
        field->setValue(value);
        field->setSuffix(suffix);
        return field;
    }

    QSpinBox* integer(int lower, int upper, int value)
    {
        auto* field = new QSpinBox(advanced);
        field->setRange(lower, upper);
        field->setValue(value);
        return field;
    }

    void refreshInputMode()
    {
        const auto suffix = QFileInfo(input->text()).suffix().toLower();
        const bool lvx = suffix == QStringLiteral("lvx") || suffix == QStringLiteral("lvx2");
        const bool csv = suffix == QStringLiteral("csv");
        if (lvx) whole->setChecked(true);
        if (csv || (wasLvx && !lvx)) exact->setChecked(true);
        wasLvx = lvx;
        exact->setEnabled(!lvx);
        whole->setEnabled(!csv);
        topic->setEnabled(suffix == QStringLiteral("bag") || suffix == QStringLiteral("db3")
                       || suffix == QStringLiteral("mcap") || suffix == QStringLiteral("yaml"));
        updateMode();
    }

    void updateMode()
    {
        if (wasLvx) {
            hint->setText(QStringLiteral("LVX/LVX2 使用文件记录的帧周期。50 ms 一帧时，100 ms 对应 2 帧。"));
        } else {
            hint->setText(whole->isChecked()
                ? QStringLiteral("合并完整录制帧，实际时长可能长于所选时间。PCAP 按 100 ms 分组，ROS 包使用原始消息边界。")
                : QStringLiteral("按点级时间戳精确截取窗口。若文件没有可靠的点级时间戳，可切换到按完整录制帧。"));
        }
    }

    static void rememberDestination(const QString& path)
    {
        QSettings settings(QStringLiteral("Livox"), QStringLiteral("LivoxViewerQT"));
        settings.setValue(QStringLiteral("AngleSpacing/outputDirectory"),
                          QDir(path).absolutePath());
    }

    void start()
    {
        if (stage != Stage::Idle) return;
        refreshInputMode();
        auto inputInfo = QFileInfo(input->text().trimmed());
        if (inputInfo.isDir()) inputInfo = QFileInfo(QDir(inputInfo.absoluteFilePath()).filePath(QStringLiteral("metadata.yaml")));
        if (!inputInfo.isFile()) {
            status->setText(QStringLiteral("请选择存在的录制文件。"));
            return;
        }
        QSet<int> unique;
        for (const auto* box : durationPresets)
            if (box->isChecked()) unique.insert(box->property("durationMs").toInt());
        auto selected = customWindows->text().trimmed();
        selected.replace(QChar(0xff0c), QLatin1Char(','));
        if (!selected.isEmpty()) for (const auto& token : selected.split(QLatin1Char(','))) {
            bool ok = false;
            const auto value = token.trimmed().toInt(&ok);
            if (!ok || value < 1 || value > 600000) {
                status->setText(QStringLiteral("自定义积分时间须为 1 至 600000 的整数（毫秒），多个值请用逗号分隔。"));
                return;
            }
            unique.insert(value);
        }
        if (unique.isEmpty()) {
            status->setText(QStringLiteral("请至少选择或填写一个积分时间。"));
            return;
        }
        auto durations = unique.values();
        std::sort(durations.begin(), durations.end());
        const auto span = qint64(starts->value() - 1) * stride->value() + durations.back();
        if (span > 3600000) {
            status->setText(QStringLiteral("总读取时长超过 1 小时。请减少采样起点数、起点步长或积分时间。"));
            return;
        }
        QStringList normalized;
        for (int ms : durations) normalized << QString::number(ms);
        if (minRange->value() >= maxRange->value() ||
            (manualElevation->isChecked() && elMin->value() >= elMax->value())) {
            status->setText(QStringLiteral("测距或俯仰角范围无效。最小值必须小于最大值。"));
            return;
        }
        const auto app = QDir(QCoreApplication::applicationDirPath());
        native = app.filePath(binName(QStringLiteral("AngleSpacingTool")));
        const auto worker = QStringLiteral("angle-spacing-worker");
        backend = app.filePath(worker + QLatin1Char('/') + binName(worker));
        QStringList scriptArgs;
        if (!QFileInfo(backend).isExecutable()) {
            const auto script = app.filePath(QStringLiteral("angle-spacing/angle_spacing.py"));
#ifdef Q_OS_WIN
            backend = QStandardPaths::findExecutable(QStringLiteral("python"));
#elif defined(Q_OS_LINUX)
            backend = QStringLiteral(ANGLE_SPACING_PYTHON);
#else
            backend = QStandardPaths::findExecutable(QStringLiteral("python3"));
#endif
            if (!QFileInfo(script).isFile()) {
                status->setText(QStringLiteral("未找到角度分析脚本：%1").arg(script));
                return;
            }
            if (!QFileInfo(backend).isExecutable()) {
                status->setText(QStringLiteral("未找到可用的 Python 解释器，请检查构建环境。\n%1").arg(backend));
                return;
            }
            scriptArgs << script;
        }
        const auto suffix = inputInfo.suffix().toLower();
        const bool needsReader = suffix != QStringLiteral("csv") && suffix != QStringLiteral("lva");
        if (needsReader && !QFileInfo(native).isExecutable()) {
            status->setText(QStringLiteral("缺少原生读取器：%1").arg(QDir::toNativeSeparators(native)));
            return;
        }
        const auto parentDir = destination->text().trimmed();
        if (parentDir.isEmpty()) {
            status->setText(QStringLiteral("请选择输出位置。"));
            return;
        }

        if (!QDir().mkpath(parentDir)) {
            status->setText(QStringLiteral("无法创建输出目录，请检查路径和写入权限。"));
            return;
        }
        rememberDestination(parentDir);
        const auto id = QUuid::createUuid().toString(QUuid::WithoutBraces).left(8);
        out = QDir(parentDir).absoluteFilePath(inputInfo.completeBaseName().left(56) + QStringLiteral("-angle-") + id);
        analysisArgs = scriptArgs;
        analysisArgs << QStringLiteral("--progress") << QStringLiteral("--out") << out
            << QStringLiteral("--windows-ms") << normalized.join(QLatin1Char(','))
            << QStringLiteral("--starts") << QString::number(starts->value())
            << QStringLiteral("--stride-ms") << QString::number(stride->value())
            << QStringLiteral("--grid-deg") << QString::number(grid->value())
            << QStringLiteral("--coverage-deg") << QString::number(coverage->value())
            << QStringLiteral("--az-center") << QString::number(azCenter->value())
            << QStringLiteral("--az-span") << QString::number(azSpan->value())
            << QStringLiteral("--min-range") << QString::number(minRange->value())
            << QStringLiteral("--max-range") << QString::number(maxRange->value());
        if (whole->isChecked()) analysisArgs << QStringLiteral("--whole-windows");
        if (manualElevation->isChecked())
            analysisArgs << QStringLiteral("--el-min") << QString::number(elMin->value())
                         << QStringLiteral("--el-max") << QString::number(elMax->value());
        if (topic->isEnabled() && !topic->text().trimmed().isEmpty())
            analysisArgs << QStringLiteral("--topic") << topic->text().trimmed();

        cancelled = false;
        log.clear();
        if (needsReader) {
            temp = std::make_unique<QTemporaryDir>();
            if (!temp->isValid()) {
                fail(QStringLiteral("无法创建临时目录。"));
                return;
            }
        }
        stdoutBuffer.clear();
        result->setRowCount(0);
        openReport->setEnabled(false);
        openFolder->setEnabled(false);
        run->setEnabled(false);
        stop->setEnabled(true);
        config->setEnabled(false);
        advanced->setEnabled(false);
        progress->show();
        auto environment = QProcessEnvironment::systemEnvironment();
        environment.insert(QStringLiteral("PYTHONUTF8"), QStringLiteral("1"));
        backendEnvironment = environment;
#ifdef Q_OS_LINUX
        if (scriptArgs.isEmpty()) {
            // The frozen worker has its own libraries. The native reader still uses the package's Qt libraries.
            backendEnvironment.remove(QStringLiteral("LD_LIBRARY_PATH"));
        }
#endif
        process.setProcessEnvironment(environment);
        process.setWorkingDirectory(app.absolutePath());
        if (!needsReader) {
            analysisArgs << inputInfo.absoluteFilePath();
            launchCompute();
            return;
        }
        const auto lva = temp->filePath(QStringLiteral("input.lva"));
        analysisArgs << QStringLiteral("--decoded-input") << lva << inputInfo.absoluteFilePath();
        QStringList nativeArgs{inputInfo.absoluteFilePath(), lva, QStringLiteral("--limit-ms"), QString::number(span)};
        if (topic->isEnabled() && !topic->text().trimmed().isEmpty())
            nativeArgs << QStringLiteral("--topic") << topic->text().trimmed();
        stage = Stage::Read;
        status->setText(QStringLiteral("正在读取录制文件…"));
        process.start(native, nativeArgs, QIODevice::ReadOnly);
    }

    void launchCompute()
    {
        stdoutBuffer.clear();
        stage = Stage::Compute;
        status->setText(QStringLiteral("正在计算角度间隔…"));
        process.setProcessEnvironment(backendEnvironment);
        process.start(backend, analysisArgs, QIODevice::ReadOnly);
    }

    void readOutput()
    {
        stdoutBuffer += process.readAllStandardOutput();
        qsizetype end = 0;
        while ((end = stdoutBuffer.indexOf('\n')) >= 0) {
            const auto line = stdoutBuffer.left(end).trimmed();
            stdoutBuffer.remove(0, end + 1);
            if (!cancelled && line == "ANALYSIS_STAGE report")
                status->setText(QStringLiteral("正在生成报告和图表…"));
            else if (!line.startsWith("ANALYSIS_STAGE "))
                appendLog(line + '\n');
        }
    }

    void appendLog(const QByteArray& bytes)
    {
        log += bytes;
        if (log.size() > 4096) log = log.right(4096);
    }

    void fail(const QString& message)
    {
        const auto raw = QString::fromUtf8(log).trimmed();
        const auto has = [&raw](const char* text) { return raw.contains(QLatin1String(text), Qt::CaseInsensitive); };
        QString details;
        if (has("Npcap"))
            details = QStringLiteral("读取 PCAPNG 需要可用的 Npcap，请确认已安装。");
        else if (has("only one lidar"))
            details = QStringLiteral("录制中含多台雷达，请先拆分为单台雷达的数据。");
        else if (has("No module named")) {
            const auto missing = raw.section(QStringLiteral("No module named "), -1).section(QLatin1Char('\n'), 0, 0);
            details = QStringLiteral("分析组件缺少模块 %1。\n运行程序：%2").arg(missing, backend);
            if (analysisArgs.first().endsWith(QStringLiteral(".py")))
                details += QStringLiteral("\n请检查该环境中的 NumPy、SciPy 和 Matplotlib，或重新配置并构建项目。");
        }
        else if (has("lacks reliable point timing"))
            details = QStringLiteral("文件没有可靠的点级时间戳。请改用“按完整录制帧”。");
        else if (has("No window could estimate"))
            details = QStringLiteral("所选窗口均无法估算角度间隔。请缩短积分时间，或检查有效点数与视场设置。");
        else if (has("no valid returns") || has("no points") || has("no frames"))
            details = QStringLiteral("没有可用点云。请检查录制内容及测距范围。");
        else if (has("FOV grid too large"))
            details = QStringLiteral("视场网格过大，请增大网格步长或缩小视场范围。");
        else if (has("Invalid elevation FOV"))
            details = QStringLiteral("无法推断有效俯仰范围，请在高级设置中指定俯仰角上下限。");
        else if (has("CSV needs") || has("Invalid CSV") || has("invalid literal"))
            details = QStringLiteral("CSV 点云格式无效，请检查 timestamp_ns、x、y、z 各列。");
        else if (has("too many points") || has("exceeds point limit") || has("MemoryError"))
            details = QStringLiteral("数据量超过处理上限，请缩短积分时间或减少采样起点数。");
        else if (has("Permission") || has("Access is denied") || has("No space"))
            details = QStringLiteral("文件读写失败，请检查目录权限和剩余磁盘空间。");
        else if (has("unsupported input"))
            details = QStringLiteral("不支持此文件格式，请选择支持的录制文件。");
        else if (has("topic"))
            details = QStringLiteral("请检查录包是否包含受支持的点云话题，以及话题名称是否正确。");
        else {
            for (const auto& line : raw.split(QLatin1Char('\n'))) {
                const auto prefix = QStringLiteral("Angle spacing: ");
                const auto cleaned = line.trimmed();
                if (cleaned.startsWith(prefix + QStringLiteral("积分时间必须")) ||
                    cleaned.startsWith(prefix + QStringLiteral("录制帧的时间戳")))
                    details = cleaned.mid(prefix.size());
            }
            if (details.isEmpty() && !raw.isEmpty())
                details = stage == Stage::Read ? QStringLiteral("请检查录制文件是否完整、格式是否正确。")
                                               : QStringLiteral("请检查输入数据、分析参数和输出目录。");
        }
        if (!raw.isEmpty()) qWarning().noquote() << raw;
        finish(details.isEmpty() ? message : message + QLatin1Char('\n') + details);
    }

    void finish(const QString& message)
    {
        stage = Stage::Idle;
        temp.reset();
        status->setText(message);
        run->setEnabled(true);
        stop->setEnabled(false);
        progress->hide();
        config->setEnabled(true);
        advanced->setEnabled(true);
        openReport->setEnabled(!cancelled && QFileInfo::exists(QDir(out).filePath(QStringLiteral("analysis_report_zh.html"))));
        openFolder->setEnabled(QFileInfo(out).isDir());
    }

    bool loadResults()
    {
        QFile summary(QDir(out).filePath(QStringLiteral("aggregate.csv")));
        if (!summary.open(QIODevice::ReadOnly | QIODevice::Text)) return false;
        // This CSV schema contains only ASCII metric names and numeric fields.
        const auto headers = summary.readLine().trimmed().split(',');
        const auto column = [&headers](const char* field) { return headers.indexOf(QByteArray(field)); };
        const auto ti = column("requested_ms"), fr = column("requested_frames"), ms = column("median_actual_ms");
        const auto hp50 = column("area_h_gap_p50_median"), hp95 = column("area_h_gap_p95_median");
        const auto vp50 = column("area_v_gap_p50_median"), vp95 = column("area_v_gap_p95_median");
        const auto cv = column("valid_coverage_ratio_median");
        if (std::min({ti, fr, ms, hp50, hp95, vp50, vp95, cv}) < 0) return false;
        while (!summary.atEnd()) {
            const auto fields = summary.readLine().trimmed().split(',');
            if (fields.size() != headers.size()) continue;
            const auto value = [&fields](qsizetype i, int precision, const QString& unit, double scale = 1.0) {
                bool ok = false;
                const auto v = fields[i].toDouble(&ok);
                return ok ? QString::number(v * scale, 'f', precision) + unit : QStringLiteral("—");
            };
            const auto duration = fields[ti].isEmpty()
                ? QStringLiteral("%1 帧 / %2").arg(QString::fromLatin1(fields[fr]), value(ms, 1, QStringLiteral(" ms")))
                : QString::fromLatin1(fields[ti]) + QStringLiteral(" ms");
            const QStringList cells{duration, value(hp50, 3, QStringLiteral("°")), value(hp95, 3, QStringLiteral("°")),
                value(vp50, 3, QStringLiteral("°")), value(vp95, 3, QStringLiteral("°")), value(cv, 1, QStringLiteral("%"), 100)};
            const int row = result->rowCount();
            result->insertRow(row);
            for (int j = 0; j < cells.size(); ++j) {
                auto* item = new QTableWidgetItem(cells[j]);
                item->setTextAlignment(Qt::AlignCenter);
                if (j == 0 && !fields[ti].isEmpty() && whole->isChecked() && !fields[ms].isEmpty())
                    item->setToolTip(QStringLiteral("整帧实际时长中位数：%1").arg(value(ms, 1, QStringLiteral(" ms"))));
                result->setItem(row, j, item);
            }
        }
        return result->rowCount() > 0;
    }

    QGroupBox* config;
    QWidget* advanced;
    QToolButton* advancedButton;
    QLineEdit *input, *destination, *customWindows, *topic;
    QList<QCheckBox*> durationPresets;
    QLabel *strideLabel, *hint, *status;
    QRadioButton *exact, *whole;
    QDoubleSpinBox *grid, *coverage, *azCenter, *azSpan, *elMin, *elMax, *minRange, *maxRange;
    QSpinBox *starts, *stride;
    QCheckBox* manualElevation;
    QTableWidget* result;
    QProgressBar* progress;
    QPushButton *run, *stop, *openReport, *openFolder;
    QString native, backend, out;
    QStringList analysisArgs;
    QByteArray log, stdoutBuffer;
    std::unique_ptr<QTemporaryDir> temp;
    QProcess process;
    QProcessEnvironment backendEnvironment;
    Stage stage = Stage::Idle;
    bool wasLvx = false, cancelled = false;
};
} // namespace

void showAngleSpacingDialog(QWidget* owner, const QString& source)
{
    auto* dialog = owner->findChild<QDialog*>(QStringLiteral("AngleSpacingDialog"), Qt::FindDirectChildrenOnly);
    if (!dialog) dialog = new AngleSpacingDialog(owner, source);
    dialog->show();
    dialog->raise();
    dialog->activateWindow();
}
