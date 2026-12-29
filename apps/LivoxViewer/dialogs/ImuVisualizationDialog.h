#ifndef LIVOXVIEWER_DIALOGS_IMUVISUALIZATIONDIALOG_H
#define LIVOXVIEWER_DIALOGS_IMUVISUALIZATIONDIALOG_H

#include "state/ImuRuntimeState.h"
#include "widgets/ImuPlot.h"

#include <QDialog>
#include <QMap>
#include <QElapsedTimer>
#include <QPoint>

#include <cstdint>

class ImuOrientationView;
class QComboBox;
class QLabel;
class QEvent;
class QFrame;
class LivoxViewerWindow;
class QListWidget;
class QPushButton;
class QSlider;
class QTimer;
class QToolButton;
class SwitchCheckBox;
class QWidget;

class ImuVisualizationDialog : public QDialog
{
public:
    explicit ImuVisualizationDialog(LivoxViewerWindow* owner, bool embedded = false);
    void refreshTheme();

protected:
    void changeEvent(QEvent* event) override;
    bool eventFilter(QObject* watched, QEvent* event) override;

private:
    void showEvent(QShowEvent* event) override;
    void hideEvent(QHideEvent* event) override;
    void syncRefreshTimer();
    QWidget* createToolbar();
    QWidget* createPlaybackControls();
    QWidget* createChartPanel(ImuPlot*& plot, const QString& title, const QString& yTitle,
                              ImuPlot::Fields fields, double minimum, double maximum);
    QWidget* createOrientationPanel();
    QWidget* createRealtimeValuesPanel();
    QWidget* createDeviceCard(const ImuVisualizationDeviceDescriptor& device);
    void refreshPlaybackControls();
    void setPinned(bool pinned);
    void refreshDeviceList();
    void updateDeviceCardSelection();
    void updateOrientationModel();
    void updateRealtimeValues(const ImuVisualizationSample* sample);
    void refreshData(bool force = false);
    void resetZoom();
    void setPaused(bool paused);
    LivoxViewerWindow* m_owner = nullptr;
    bool m_embedded = false;
    QListWidget* m_deviceList = nullptr;
    SwitchCheckBox* m_autoScaleSwitch = nullptr;
    QPushButton* m_pauseButton = nullptr;
    QToolButton* m_pinButton = nullptr;
    QFrame* m_playbackBar = nullptr;
    QPushButton* m_playPauseButton = nullptr;
    QPushButton* m_firstFrameButton = nullptr;
    QPushButton* m_prevFrameButton = nullptr;
    QPushButton* m_nextFrameButton = nullptr;
    QPushButton* m_lastFrameButton = nullptr;
    QSlider* m_progressSlider = nullptr;
    QComboBox* m_speedCombo = nullptr;
    QComboBox* m_modeCombo = nullptr;
    QLabel* m_playbackFileLabel = nullptr;
    QLabel* m_playbackTimeLabel = nullptr;
    QLabel* m_playbackFrameLabel = nullptr;
    QLabel* m_liveValueLabels[3][3] = {};
    QTimer* m_refreshTimer = nullptr;
    ImuPlot* m_accChart = nullptr;
    ImuPlot* m_gyroChart = nullptr;
    ImuPlot* m_attitudeChart = nullptr;
    QVector<ImuVisualizationSample> m_samples;
    QElapsedTimer m_valuesRefresh;
    QElapsedTimer m_deviceRefresh;
    ImuOrientationView* m_orientationView = nullptr;
    QMap<uint32_t, ImuVisualizationDeviceDescriptor> m_devicesByHandle;
    uint32_t m_currentHandle = 0;
    uint32_t m_lastSampleHandle = 0;
    uint64_t m_lastSampleRevision = 0;
    bool m_haveCurrentHandle = false;
    bool m_valuesDirty = false;
    bool m_paused = false;
    bool m_updatingPlaybackControls = false;
    bool m_progressSliderDragging = false;
};

#endif // LIVOXVIEWER_DIALOGS_IMUVISUALIZATIONDIALOG_H
