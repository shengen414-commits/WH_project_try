const PPR = 12.0; // 编码器分辨率
const KMH_PER_RPM = 0.007173; // 时速换算系数：km/h = abs(RPM) * KMH_PER_RPM
let isRcMode = false;
let maxKmh = 0.0;

// --- 摄像头切换逻辑 ---
function syncCameraLayout() {
    const leftOn = document.getElementById('cam-toggle-left').checked;
    const rightOn = document.getElementById('cam-toggle-right').checked;
    const videoContainer = document.getElementById('video-container');
    const leftBox = document.getElementById('box-left');
    const rightBox = document.getElementById('box-right');
    const leftImg = document.getElementById('img-left');
    const rightImg = document.getElementById('img-right');
    const visibleCount = (leftOn ? 1 : 0) + (rightOn ? 1 : 0);

    videoContainer.style.display = visibleCount > 0 ? 'flex' : 'none';
    leftBox.style.display = leftOn ? 'block' : 'none';
    rightBox.style.display = rightOn ? 'block' : 'none';

    if (window.cameraPreview) {
        window.cameraPreview.setEnabled('left', leftOn);
        window.cameraPreview.setEnabled('right', rightOn);
    }
    if (!leftOn) {
        leftImg.removeAttribute('src');
        document.getElementById('fps-left').innerText = "STANDBY";
    }

    if (!rightOn) {
        rightImg.removeAttribute('src');
        document.getElementById('fps-right').innerText = "STANDBY";
    }

    leftBox.classList.toggle('single-mode', visibleCount === 1 && leftOn);
    rightBox.classList.toggle('single-mode', visibleCount === 1 && rightOn);
}

function toggleCamera(camera) {
    const isLeft = camera === 'left';
    const checkbox = document.getElementById(isLeft ? 'cam-toggle-left' : 'cam-toggle-right');
    const isChecked = checkbox.checked;
    const img = document.getElementById(isLeft ? 'img-left' : 'img-right');
    const fps = document.getElementById(isLeft ? 'fps-left' : 'fps-right');

    fetch(`/toggle_cam?camera=${camera}&state=${isChecked ? 'on' : 'off'}`);

    if (!isLeft) {
        const recordCamera = document.getElementById('fusion-record-camera');
        if (recordCamera && !recordCamera.disabled) recordCamera.checked = isChecked;
    }
    if (!isChecked) {
        img.removeAttribute('src');
        fps.innerText = "STANDBY";
    }

    syncCameraLayout();
}

function toggleRightCam() {
    toggleCamera('right');
}

syncCameraLayout();
const fusionRecordCamera = document.getElementById('fusion-record-camera');
if (fusionRecordCamera) fusionRecordCamera.checked = document.getElementById('cam-toggle-right').checked;

// --- 图表初始化逻辑 ---
const maxDataPoints = 50;
let timeTicks = 0;
const commonOptions = {
    responsive: true, maintainAspectRatio: false, animation: false,
    scales: { x: { display: false }, y: { grid: { color: '#333' }, ticks: { color: '#888' } } },
    plugins: { legend: { display: false } }
};

const posChart = new Chart(document.getElementById('posChart').getContext('2d'), {
    type: 'line',
    data: { labels: [], datasets: [{ label: 'Revolutions', data: [], borderColor: '#00aaff', borderWidth: 2, pointRadius: 0, tension: 0.1 }] },
    options: { ...commonOptions, plugins: { ...commonOptions.plugins, title: { display: true, text: '累计圈数', color: '#00aaff' } } }
});

const speedChart = new Chart(document.getElementById('speedChart').getContext('2d'), {
    type: 'line',
    data: { labels: [], datasets: [{ label:'RPM', data: [], borderColor: '#ff8800', borderWidth: 2, pointRadius: 0, tension: 0.1 }] },
    options: { ...commonOptions, plugins: { ...commonOptions.plugins, title: { display: true, text: '转速 (RPM)', color: '#ff8800' } } }
});

const kmhChart = new Chart(document.getElementById('kmhChart').getContext('2d'), {
    type: 'line',
    data: { labels: [], datasets: [{ label:'km/h', data: [], borderColor: '#00ff88', borderWidth: 2, pointRadius: 0, tension: 0.1 }] },
    options: { ...commonOptions, plugins: { ...commonOptions.plugins, title: { display: true, text: '车速 (km/h)', color: '#00ff88' } } }
});

const chartVisibilityStorageKey = 'whDashboardChartVisibility';
const chartByTarget = {
    pos: posChart,
    rpm: speedChart,
    kmh: kmhChart,
};

function loadChartVisibility() {
    try {
        const savedVisibility = JSON.parse(localStorage.getItem(chartVisibilityStorageKey) || '{}');
        document.querySelectorAll('.chart-toggle-input').forEach(input => {
            const target = input.dataset.chartTarget;
            if (typeof savedVisibility[target] === 'boolean') {
                input.checked = savedVisibility[target];
            }
        });
    } catch (error) {
        console.warn('图表显示设置读取失败:', error);
    }
}

function syncChartVisibility() {
    const chartContainer = document.getElementById('charts-container');
    let visibleCount = 0;
    const visibleTargets = [];
    const visibilityState = {};

    document.querySelectorAll('.chart-toggle-input').forEach(input => {
        const target = input.dataset.chartTarget;
        const chartBox = document.querySelector(`[data-chart-box="${target}"]`);
        if (!chartBox) return;

        visibilityState[target] = input.checked;
        chartBox.classList.toggle('chart-hidden', !input.checked);
        if (input.checked) {
            visibleCount += 1;
            visibleTargets.push(target);
        }
    });

    try {
        localStorage.setItem(chartVisibilityStorageKey, JSON.stringify(visibilityState));
    } catch (error) {
        console.warn('图表显示设置保存失败:', error);
    }
    chartContainer.classList.toggle('charts-collapsed', visibleCount === 0);
    requestAnimationFrame(() => {
        visibleTargets.forEach(target => {
            chartByTarget[target].resize();
            chartByTarget[target].update('none');
        });
    });
}

document.querySelectorAll('.chart-toggle-input').forEach(input => {
    input.addEventListener('change', syncChartVisibility);
});
loadChartVisibility();
syncChartVisibility();

// --- 后台数据轮询 ---
function renderFpsStats(data) {
    if (document.getElementById('cam-toggle-left').checked) {
        const capture = data.left_capture > 0 ? `采集 ${data.left_capture.toFixed(1)} / ` : '';
        document.getElementById('fps-left').innerText = `${capture}检测取帧 ${data.left} FPS`;
    }
    if (document.getElementById('cam-toggle-right').checked) {
        const negotiated = data.right_negotiated > 0 ? ` / 协商 ${data.right_negotiated.toFixed(1)} FPS` : '';
        const format = data.right_native_mjpeg ? ' · MJPEG 直存' : '';
        document.getElementById('fps-right').innerText = `采集 ${data.right} FPS${negotiated}${format}`;
    }
}

function renderSensorStats(data) {
    const revolutions = (parseFloat(data.position) / PPR).toFixed(2);
    const rpmValue = (parseFloat(data.speed) / PPR) * 60;
    const rpm = rpmValue.toFixed(1);
    const kmhValue = Math.abs(rpmValue) * KMH_PER_RPM;
    const kmh = kmhValue.toFixed(2);
    maxKmh = Math.max(maxKmh, kmhValue);

    document.getElementById('sensor-pos').innerText = revolutions;
    document.getElementById('sensor-speed').innerText = data.encoder_fresh ? rpm : '--';
    document.getElementById('sensor-kmh').innerText = data.encoder_fresh ? kmh : '--';
    document.getElementById('sensor-max-kmh').innerText = maxKmh.toFixed(2);

    posChart.data.labels.push(timeTicks);
    posChart.data.datasets[0].data.push(revolutions);
    speedChart.data.labels.push(timeTicks);
    speedChart.data.datasets[0].data.push(rpm);
    kmhChart.data.labels.push(timeTicks);
    kmhChart.data.datasets[0].data.push(kmh);

    if (posChart.data.labels.length > maxDataPoints) {
        posChart.data.labels.shift(); posChart.data.datasets[0].data.shift();
        speedChart.data.labels.shift(); speedChart.data.datasets[0].data.shift();
        kmhChart.data.labels.shift(); kmhChart.data.datasets[0].data.shift();
    }
    posChart.update('none'); speedChart.update('none'); kmhChart.update('none');
    timeTicks++;

    // 双向同步逻辑
    const serverMode = data.mode;
    const serverThrottle = parseInt(data.throttle);
    const rcWarning = document.getElementById('rc-warning');
    const wasRcMode = isRcMode;
    isRcMode = (serverMode === 'RC');
    document.getElementById('esc-pwm-actual').textContent = data.esc_pwm_us ?? '—';
    renderLineSteering(data.steering || {});

    if (isRcMode) {
        // 遥控器夺权了！显示红条警告
        rcWarning.style.display = 'block';

        // 只要你的手没有正在按着网页摇杆，UI就会像被鬼附身一样跟着遥控器动！
        if (!isDragging) {
            syncUIFromRemote(serverThrottle);
        }
    } else {
        // 网页控制中，隐藏红条
        rcWarning.style.display = 'none';
        if (wasRcMode) {
            numericOutputToggle.checked = false;
            updateDriveState(THROTTLE_NEUTRAL, 'system', false);
        }
    }
}

let lineSteeringPending = false;
let linePreparing = false, lineStartGeneration = 0;
let lastLineSteeringState = {};
let lineSteeringExpectedRequest = null;
let lineSteeringAwaitingConfirmation = false;
let lineSteeringConfirmationTimer = null;
let lineSteeringConfirmationExpired = false;
function clearLineConfirmationTimer() {
    if (lineSteeringConfirmationTimer !== null) clearTimeout(lineSteeringConfirmationTimer);
    lineSteeringConfirmationTimer = null;
}
function renderLineSteering(state) {
    lastLineSteeringState = state;
    const commandRequest = state.request || {};
    if (lineSteeringExpectedRequest !== null && commandRequest.id === lineSteeringExpectedRequest) {
        if (commandRequest.status !== 'pending' && commandRequest.status !== 'idle') {
            clearLineConfirmationTimer();
            lineSteeringAwaitingConfirmation = false;
            document.getElementById('line-steering-message').innerText = commandRequest.message || '';
        } else if (!lineSteeringConfirmationExpired) {
            document.getElementById('line-steering-message').innerText = commandRequest.message || '';
        }
    }
    const labels = { LINE: '巡线已开启', YAW: '外部横摆控制已开启', FAULT: '故障，动力已锁定中位', OFF: '已关闭' };
    const reasons = {tracking:'正在响应偏差', centered:'已居中', centering:'正在回中',
        controller_invalid:'控制算法输出无效，已停止', armed:'已开启转向，动力保持中位', disabled:'已关闭',
        line_lost:'未检测到线，请重新对准后开启',line_waiting:'0个探头命中：归中等待胶带，动力保持中位', line_ambiguous:'多条线或全通道命中，请检查赛道及极性',line_too_wide:'命中超过三个探头，已归中；只允许0～3个连续探头命中',
        line_stale:'巡线数据超时', no_line_frame:'巡线尚无完整数据帧，请检查初始化与接线',
        no_valid_line:'没有有效巡线数据，未开启', gyro_stale:'陀螺仪反馈超时',
        no_valid_gyro:'没有有效陀螺仪数据', no_valid_yaw_source:'外部目标或陀螺仪尚未接入',
        target_stale:'外部目标超时', rc_takeover:'遥控油门已接管，自动转向关闭',
        manual_reverse:'巡线因手动倒车请求关闭，舵机已归中',
        reverse_not_supported:'当前自动模式已停止倒车请求', control_gap:'控制采样间隔过长',
        arm_requires_neutral_normal_mode:'需归中油门并退出遥控或制动状态',
        pwm_attach_failed:'舵机 PWM 初始化失败', steering_output_failed:'舵机输出失败',
        waiting_forward_motion:'等待前进油门，陀螺仪控制暂未运行'};
    const target = document.getElementById('line-steering-status');
    const algorithms = {BASIC:'基础反向响应', PROP:'可调比例反向响应', PID:'PID', GYRO:'角速度闭环'};
    const algorithmLabel = state.algo ? ` | 算法 ${algorithms[state.algo] || state.algo}` : '';
    const directionLabel = state.dir ? ` | 方向 ${state.dir}` : '';
    const cuts = state.cuts == null ? '' : ` | 丢线断动力 ${state.cuts} 次`;
    target.innerText = state.mode && state.fresh ?
        `巡线转向：${labels[state.mode] || state.mode}${algorithmLabel}${directionLabel} | 偏差 ${state.reason==='line_waiting'?'—':state.e ?? '—'} | 舵机 ${state.pwm || '—'} us${cuts} | ${reasons[state.reason] || state.reason || ''}` :
        '巡线转向：暂无新鲜状态，请确认已烧录新版正常固件。';
    document.getElementById('line-steering-on').disabled = lineSteeringPending || lineSteeringAwaitingConfirmation || isRcMode || (state.fresh && ['LINE', 'YAW'].includes(state.mode));
    document.getElementById('line-steering-off').disabled = lineSteeringPending && !linePreparing;
}
async function requestLineSteering(enabled) {
    if(!enabled&&linePreparing){
        lineStartGeneration++;
        document.getElementById('line-steering-message').innerText='已取消开启；参数确认结束后保持关闭';
        return;
    }
    if (enabled && globalThis.manualSteeringBlocking && globalThis.manualSteeringBlocking()) {
        document.getElementById('line-steering-message').innerText = '请先归中退出手动舵机测试';
        return;
    }
    if (lineSteeringPending || (enabled && lineSteeringAwaitingConfirmation)) return;
    lineSteeringPending = true;
    document.getElementById('line-steering-on').disabled = true;
    document.getElementById('line-steering-off').disabled = true;
    const label = document.getElementById('line-steering-message');
    const generation=++lineStartGeneration;
    try {
        if(enabled&&typeof ensureLineResponseApplied==='function'){
            linePreparing=true;
            document.getElementById('line-steering-off').disabled=false;
            label.innerText='正在应用当前比例参数，确认后再开启巡线…';
            await ensureLineResponseApplied();
            if(generation!==lineStartGeneration)throw new Error('已取消开启巡线');
            linePreparing=false;
        }
        const response = await fetchWithTimeout('/steering/line', {
            method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({enabled})
        }, 1500);
        const data = await response.json();
        if (!response.ok) throw new Error(data.error || `HTTP ${response.status}`);
        label.innerText = data.message;
        clearLineConfirmationTimer();
        lineSteeringExpectedRequest = data.request_id ?? null;
        lineSteeringConfirmationExpired = false;
        lineSteeringAwaitingConfirmation = true;
        lineSteeringConfirmationTimer = setTimeout(() => {
            lineSteeringConfirmationExpired = true;
            lineSteeringAwaitingConfirmation = false;
            label.innerText = '未收到 ESP32 命令确认：请确认已烧录新版 esp32dev 固件，并检查串口连接及后台状态刷新。';
            renderLineSteering(lastLineSteeringState);
        }, 3500);
        if (!enabled) { numericOutputToggle.checked = false; pendingThrottle = null; updateDriveState(1500, 'system', false); }
    } catch (error) {
        clearLineConfirmationTimer(); lineSteeringExpectedRequest = null;
        lineSteeringAwaitingConfirmation = false; label.innerText = error.message;
    }
    finally { linePreparing=false; lineSteeringPending = false; renderLineSteering(lastLineSteeringState); }
}

// --- 录制功能 ---
function captureSnapshot() {
    const btn = document.getElementById('snapshot-btn');
    const status = document.getElementById('snapshot-status');
    btn.disabled = true;
    btn.innerText = "⏳ 正在保存...";
    status.innerText = "单张拍摄: 正在读取左右摄像头";

    fetch('/capture_snapshot', { method: 'POST', cache: 'no-store' })
        .then(async response => {
            const data = await response.json();
            if (!response.ok) {
                throw new Error(data.message || '单张拍摄失败');
            }
            return data;
        })
        .then(data => {
            status.innerText = `单张拍摄: 已保存 ${data.folder}/left.jpg 和 right.jpg`;
        })
        .catch(error => {
            console.error("单张拍摄失败:", error);
            status.innerText = `单张拍摄失败: ${error.message}`;
        })
        .finally(() => {
            btn.disabled = false;
            btn.innerText = "📸 保存当前双目图片";
        });
}

function renderRecordStatus(data) {
    const btn = document.getElementById('rec-btn');
    const label = document.getElementById('record-status');
    const camera = data.right_camera;
    const images = camera ? ` | 右相机 ${camera.frames_saved} 帧` +
        (Number.isFinite(camera.saved_fps) ? ` · ${camera.saved_fps.toFixed(1)} FPS` : '') +
        ` | 丢帧 ${camera.queue_drops || 0}` : '';
    btn.disabled = !!data.active;
    btn.innerText = data.active ? (data.status === 'recording' ? '⏳ 正在记录右相机和车速...' : '💾 正在保存图片和匹配数据...') : '🔴 记录右相机和车速 (3秒)';
    if (data.status === 'error') label.innerText = `多源记录失败: ${data.message}`;
    else if (data.status === 'saved') label.innerText = `已保存 ${data.sample_count || 0} 条传感器数据 | 缺样 ${data.sequence_gaps || 0} | 写盘丢样 ${data.queue_drops || 0}${images}`;
    else if (data.active) label.innerText = `多源记录: ${data.status === 'recording' ? '记录中' : '保存中'} | ${data.sample_count || 0} samples${images}`;
}
async function refreshRecordStatus() {
    if (window.dashboardPolling) return window.dashboardPolling.refresh();
}

async function startRecord() {
    const btn = document.getElementById('rec-btn');
    const label = document.getElementById('record-status');
    btn.disabled = true;
    try {
        const response = await fetch('/start_record');
        const data = await response.json();
        if (!response.ok || data.status !== 'started') throw new Error(data.message || '记录启动失败');
        await refreshRecordStatus();
    } catch (error) {
        btn.disabled = false;
        btn.innerText = '🔴 记录右相机和车速 (3秒)';
        label.innerText = error.message;
    }
}

let fusionRecordPending = false;
let fusionRecordState = {};
let fusionRecordError = '';
function renderFusionRecord(data) {
    const start = document.getElementById('fusion-record-start');
    if (!data || !start) return;
    fusionRecordState = data;
    const stop = document.getElementById('fusion-record-stop');
    const status = document.getElementById('fusion-record-status');
    const recording = data.status === 'recording';
    const busy = recording || data.status === 'saving';
    start.disabled = busy || fusionRecordPending;
    stop.disabled = !recording || fusionRecordPending;
    fusionRecordCamera.disabled = busy || fusionRecordPending;
    const counts = `${data.rows || 0} 条控制数据 · 缺样 ${data.sequence_gaps || 0} · 写盘丢样 ${data.queue_drops || 0}`;
    const camera = data.right_camera;
    const video = camera ? ` · 保存 ${camera.frames_saved} 帧 · 丢帧 ${camera.queue_drops || 0}` : '';
    const mode = data.with_camera ? '控制日志和右相机' : '控制日志';
    const elapsed = Number(data.elapsed_sec || 0).toFixed(1);
    const labels = {
        recording: `记录中 · ${mode} · ${elapsed} 秒 · ${counts}`,
        saving: `正在保存${mode}…`,
        saved: `已保存 · ${counts}${video} · ${data.folder}`,
        error: `保存结果 · ${data.message} · ${counts}${video} · ${data.folder}`,
    };
    status.textContent = fusionRecordError || labels[data.status] || '空闲';
}

async function commandFusionRecord(action) {
    if (fusionRecordPending) return;
    fusionRecordPending = true;
    fusionRecordError = '';
    renderFusionRecord(fusionRecordState);
    try {
        const options = { method: 'POST' };
        if (action === 'start') {
            options.headers = { 'Content-Type': 'application/json' };
            options.body = JSON.stringify({ with_camera: fusionRecordCamera.checked });
        }
        const response = await fetch(`/fusion-record/${action}`, options);
        const data = await response.json();
        if (!response.ok) throw new Error(data.message || '记录请求失败');
        fusionRecordState = data;
        if (window.dashboardPolling) await window.dashboardPolling.refresh();
    } catch (error) {
        fusionRecordError = error.message;
    } finally {
        fusionRecordPending = false;
        renderFusionRecord(fusionRecordState);
    }
}

let speedRecordActive = false;

function formatDuration(seconds) {
    const totalSeconds = Math.max(0, Math.floor(seconds || 0));
    const minutes = Math.floor(totalSeconds / 60).toString().padStart(2, '0');
    const secs = (totalSeconds % 60).toString().padStart(2, '0');
    return `${minutes}:${secs}`;
}

function updateSpeedRecordUI(data) {
    const btn = document.getElementById('speed-rec-btn');
    const status = document.getElementById('speed-record-status');
    if (!btn || !status) return;

    speedRecordActive = !!data.active;
    btn.classList.toggle('recording', speedRecordActive);
    btn.innerText = speedRecordActive ? "⏹ 停止速度记录" : "📈 开始速度记录";

    const elapsed = formatDuration(data.elapsed_sec || 0);
    const maxDuration = formatDuration(data.max_duration_sec || 600);
    const samples = data.sample_count || 0;
    const rate = Number.isFinite(data.saved_hz) ? `${data.saved_hz.toFixed(1)} Hz` : '等待数据';
    const losses = `保存频率 ${rate} | 缺样 ${data.sequence_gaps || 0} | 写盘丢样 ${data.queue_drops || 0}`;
    if (data.message) {
        status.innerText = data.message;
        return;
    }

    if (speedRecordActive) {
        status.innerText = `速度记录: 记录中 ${elapsed} / ${maxDuration} | ${samples} samples | ${losses}`;
    } else if (data.file_path) {
        status.innerText = `速度记录: 已停止 ${elapsed} | ${samples} samples | ${data.finalized ? '保存完成' : '正在保存'} | ${data.stop_reason || 'stopped'} | ${losses}`;
    } else {
        status.innerText = `速度记录: 空闲 | 上限 ${maxDuration}`;
    }
}

function refreshSpeedRecordStatus() {
    if (window.dashboardPolling) return window.dashboardPolling.refresh();
}

function toggleSpeedRecord() {
    const btn = document.getElementById('speed-rec-btn');
    const endpoint = speedRecordActive ? '/speed_record/stop' : '/speed_record/start';
    btn.disabled = true;

    fetch(endpoint, { method: 'POST', cache: 'no-store' })
        .then(r => r.json())
        .then(updateSpeedRecordUI)
        .catch(error => {
            console.error("速度记录切换失败:", error);
            refreshSpeedRecordStatus();
        })
        .finally(() => {
            btn.disabled = false;
        });
}


// ==========================================
// 线控摇杆与定速巡航双模逻辑
// ==========================================
const knob = document.getElementById('joy-knob');
const slider = document.getElementById('throttle-slider');
const throttleDisplay = document.getElementById('throttle-val');
const throttleInput = document.getElementById('throttle-input');
const numericOutputToggle = document.getElementById('numeric-output-toggle');
const numericBoostToggle = document.getElementById('numeric-boost-toggle');

let isDragging = false;
let startY = 0;
let currentTop = 80;
const maxTop = 160;
const minTop = 0;
let lastSendTime = 0;
const THROTTLE_MIN = 1000;
const THROTTLE_MAX = 2000;
const THROTTLE_NEUTRAL = 1500;
const BRAKE_REVERSE_DURATION_MS = 2000;
const BRAKE_REVERSE_MIN_DELTA = 80;
const BRAKE_REVERSE_MAX_DELTA = 300;
const BRAKE_REVERSE_DEADBAND_DELTA = 50;
let brakeSequenceUntil = 0;
let brakeNeutralTimer = null;

// ==========================================
// 发送引擎：防堵塞 + 丢帧保最新
// ==========================================
let isSending = false;      // 网络锁：当前是否正在发数据？
let pendingThrottle = null; // 暂存区：记录最新的油门值
let activeThrottleController = null;
let lastHeartbeatTime = 0;
let throttleRequestStartedAt = 0;
const THROTTLE_FETCH_TIMEOUT_MS = 900;
const THROTTLE_SEND_RECOVER_MS = 1200;
const THROTTLE_HEARTBEAT_MS = 250;

function fetchWithTimeout(url, options = {}, timeoutMs = THROTTLE_FETCH_TIMEOUT_MS) {
    const controller = options.controller || new AbortController();
    const { controller: _controller, ...fetchOptions } = options;
    const timeoutId = setTimeout(() => controller.abort(), timeoutMs);

    return fetch(url, {
        cache: 'no-store',
        ...fetchOptions,
        signal: controller.signal,
    }).finally(() => clearTimeout(timeoutId));
}

function recoverStaleThrottleRequest() {
    if (!isSending || throttleRequestStartedAt === 0) return;
    if (Date.now() - throttleRequestStartedAt <= THROTTLE_SEND_RECOVER_MS) return;

    console.warn("Throttle request watchdog recovered a stuck send.");
    if (activeThrottleController) {
        activeThrottleController.abort();
    }
    activeThrottleController = null;
    isSending = false;
    throttleRequestStartedAt = 0;
}

function isBrakeSequenceActive() {
    return Date.now() < brakeSequenceUntil;
}

function calculateReverseBrakePwm(currentPwm) {
    const pwm = clampThrottleValue(currentPwm, THROTTLE_NEUTRAL);
    const delta = pwm - THROTTLE_NEUTRAL;
    if (delta <= BRAKE_REVERSE_DEADBAND_DELTA) {
        return THROTTLE_NEUTRAL;
    }

    let reverseDelta = Math.round(delta * BRAKE_REVERSE_MAX_DELTA / (THROTTLE_MAX - THROTTLE_NEUTRAL));
    reverseDelta = Math.max(BRAKE_REVERSE_MIN_DELTA, Math.min(BRAKE_REVERSE_MAX_DELTA, reverseDelta));
    return THROTTLE_NEUTRAL - reverseDelta;
}

function sendThrottleCommand(val, useBoost = false) {
    if (Number(val) !== THROTTLE_NEUTRAL && globalThis.manualSteeringBlocking && globalThis.manualSteeringBlocking()) return;
    if (isBrakeSequenceActive()) return;
    pendingThrottle = { value: val, boost: useBoost }; // 永远用最新值覆盖暂存区
    recoverStaleThrottleRequest();

    // 如果网络通道是空闲的，立刻开火！如果正在忙，就随它去，暂存区已经更新了
    if (!isSending) {
        flushThrottleQueue();
    }
}

function flushThrottleQueue() {
    recoverStaleThrottleRequest();
    if (pendingThrottle && Number(pendingThrottle.value) !== THROTTLE_NEUTRAL &&
            globalThis.manualSteeringBlocking && globalThis.manualSteeringBlocking()) pendingThrottle = null;
    if (isSending) return;
    if (pendingThrottle === null) return;

    // 把暂存区的值拿出来准备发送，并清空暂存区
    let commandToSend = pendingThrottle;
    pendingThrottle = null;

    isSending = true; // 上锁！
    activeThrottleController = new AbortController();
    throttleRequestStartedAt = Date.now();

    // 发起 HTTP 请求
    const boostQuery = commandToSend.boost ? '&boost=1' : '';
    fetchWithTimeout(`/set_throttle?val=${commandToSend.value}${boostQuery}`, {
        method: 'POST',
        controller: activeThrottleController,
    }, 700)
        .then(response => {
            // 请求完成，解锁！
            isSending = false;
            activeThrottleController = null;
            throttleRequestStartedAt = 0;

            // 🚀 核心：如果在我们发送的这零点几秒内，用户又拖了滑块（暂存区不为空）
            // 那就休息 100 毫秒后，再发一次最新的！
            if (pendingThrottle !== null) {
                setTimeout(flushThrottleQueue, 100);
            }
        })
        .catch(error => {
            console.error("指令下发失败:", error);
            isSending = false; // 报错也要解锁，防止死锁
            activeThrottleController = null;
            throttleRequestStartedAt = 0;
            if (pendingThrottle !== null) {
                setTimeout(flushThrottleQueue, 100);
            }
        });
}

// ==========================================
// 🚨 紧急刹车专属逻辑
// ==========================================
function triggerEStop() {
    const sourcePwm = clampThrottleValue(slider.value, THROTTLE_NEUTRAL);
    const brakePwm = calculateReverseBrakePwm(sourcePwm);

    // 1. 强行清空节流阀的暂存区，掐断还没发出的网络请求
    pendingThrottle = null;
    if (activeThrottleController) {
        activeThrottleController.abort();
        activeThrottleController = null;
    }
    isSending = false;
    throttleRequestStartedAt = 0;
    brakeSequenceUntil = Date.now() + BRAKE_REVERSE_DURATION_MS;
    numericOutputToggle.checked = false;
    if (brakeNeutralTimer) {
        clearTimeout(brakeNeutralTimer);
    }

    // 2. 将网页 UI 瞬间打到反向制动 PWM，2 秒后归中
    updateDriveState(brakePwm, 'system', false);
    brakeNeutralTimer = setTimeout(() => {
        if (!isBrakeSequenceActive()) {
            updateDriveState(THROTTLE_NEUTRAL, 'system', false);
            brakeNeutralTimer = null;
        }
    }, BRAKE_REVERSE_DURATION_MS);

    // 3. 呼叫后端的专属急停接口
    fetchWithTimeout('/e_stop', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ val: sourcePwm })
    }, THROTTLE_FETCH_TIMEOUT_MS).then(response => response.json()).then(data => {
        if (typeof data.brake_pwm === 'number') {
            updateDriveState(data.brake_pwm, 'system', false);
        }
        console.log("🚨 反向制动指令已送达底层！", data);
    }).catch(error => {
        console.error("反向制动指令发送失败:", error);
    });
}

function clampThrottleValue(value, fallback = THROTTLE_NEUTRAL) {
    const parsed = parseInt(value, 10);
    if (Number.isNaN(parsed)) return fallback;
    return Math.max(THROTTLE_MIN, Math.min(THROTTLE_MAX, parsed));
}

function readNumericThrottleValue() {
    const pwm = clampThrottleValue(throttleInput.value, THROTTLE_NEUTRAL);
    throttleInput.value = pwm;
    return pwm;
}

function parkThrottleForManualSteering() {
    numericOutputToggle.checked = false;
    pendingThrottle = null;
    if (activeThrottleController) activeThrottleController.abort();
    updateDriveState(THROTTLE_NEUTRAL, 'system', false);
}

function toggleNumericThrottleOutput() {
    if (numericOutputToggle.checked) {
        updateDriveState(readNumericThrottleValue(), 'numeric');
    } else {
        updateDriveState(THROTTLE_NEUTRAL, 'system');
    }
}

function toggleNumericBoost() {
    if (numericOutputToggle.checked) {
        updateDriveState(readNumericThrottleValue(), 'numeric');
    }
}

// 👑 核心状态机：同步滑块、摇杆和显示器
function updateDriveState(pwm, source, shouldSend = true) {
    pwm = clampThrottleValue(pwm, THROTTLE_NEUTRAL);

    // 1. 更新数字和颜色
    throttleDisplay.innerText = pwm;
    if(pwm > 1550) throttleDisplay.style.color = '#ff8800';
    else if(pwm < 1450) throttleDisplay.style.color = '#00aaff';
    else throttleDisplay.style.color = '#ffffff';

    throttleInput.value = pwm;

    // 2. 如果不是滑块自己在动，让滑块跟着动
    if (source !== 'slider') {
        slider.value = pwm;
    }

    // 3. 如果不是摇杆自己在动，让物理摇杆跟着动
    if (source !== 'joystick') {
        let y = Math.round((THROTTLE_MAX - pwm) / (THROTTLE_MAX - THROTTLE_MIN) * maxTop);
        knob.style.transition = 'top 0.3s cubic-bezier(0.175, 0.885, 0.32, 1.275)';
        knob.style.top = y + 'px';
        currentTop = y;
    }

    // 4. 下发底层指令
    if (shouldSend) {
        const useBoost = pwm > THROTTLE_NEUTRAL && source === 'numeric' && numericOutputToggle.checked && numericBoostToggle.checked;
        sendThrottleCommand(pwm, useBoost);
    }
}

// === 监听：定速巡航滑块 ===
slider.addEventListener('input', function() {
    updateDriveState(this.value, 'slider');
});

throttleInput.addEventListener('input', function() {
    const rawValue = this.value.trim();
    if (rawValue === '') {
        if (numericOutputToggle.checked) {
            updateDriveState(THROTTLE_NEUTRAL, 'numeric');
        }
        return;
    }

    const parsed = parseInt(rawValue, 10);
    if (Number.isNaN(parsed)) return;

    if (parsed > THROTTLE_MAX) {
        this.value = THROTTLE_MAX;
    } else if (rawValue.length >= 4 && parsed < THROTTLE_MIN) {
        this.value = THROTTLE_MIN;
    }

    if (numericOutputToggle.checked && this.value.length >= 4) {
        updateDriveState(clampThrottleValue(this.value), 'numeric');
    }
});

throttleInput.addEventListener('change', function() {
    const pwm = readNumericThrottleValue();
    if (numericOutputToggle.checked) {
        updateDriveState(pwm, 'numeric');
    }
});

// === 监听：物理摇杆 ===
function startDrag(clientY) {
    isDragging = true;
    startY = clientY - currentTop;
    knob.style.transition = 'none'; // 关闭弹簧动画，实现零延迟跟手
}

function onDrag(clientY) {
    if (!isDragging) return;
    let y = clientY - startY;
    y = Math.max(minTop, Math.min(y, maxTop));
    currentTop = y;
    knob.style.top = y + 'px'; // 实时改变物理位置

    let pwm = Math.round(THROTTLE_MAX - (y / maxTop) * (THROTTLE_MAX - THROTTLE_MIN));
    updateDriveState(pwm, 'joystick');
}

function stopDrag() {
    if (isDragging) {
        isDragging = false;
        // 松开摇杆：解除一切巡航，瞬间归中！
        updateDriveState(THROTTLE_NEUTRAL, 'system');
    }
}

// 绑定电脑鼠标
knob.addEventListener('mousedown', (e) => startDrag(e.clientY));
document.addEventListener('mousemove', (e) => onDrag(e.clientY));
document.addEventListener('mouseup', stopDrag);

// 绑定手机触摸屏
knob.addEventListener('touchstart', (e) => startDrag(e.touches[0].clientY), {passive: false});
document.addEventListener('touchmove', (e) => { e.preventDefault(); onDrag(e.touches[0].clientY); }, {passive: false});
document.addEventListener('touchend', stopDrag);
document.addEventListener('touchcancel', stopDrag);

// === 监听：面板按钮 ===
function setThrottle(val) {
    updateDriveState(val, 'system');
}

setInterval(() => {
    const pwm = parseInt(slider.value, 10);
    recoverStaleThrottleRequest();
    if (!document.hidden && !isRcMode && !isBrakeSequenceActive() && pwm !== THROTTLE_NEUTRAL && Date.now() - lastHeartbeatTime > THROTTLE_HEARTBEAT_MS) {
        lastHeartbeatTime = Date.now();
        sendThrottleCommand(pwm);
    }
}, 300);

// 👻 幽灵同步函数：专门负责让UI跟着底层跑，但不向Python发指令
function syncUIFromRemote(pwm) {
    pwm = clampThrottleValue(pwm, THROTTLE_NEUTRAL);

    throttleDisplay.innerText = pwm;
    if(pwm > 1550) throttleDisplay.style.color = '#ff8800';
    else if(pwm < 1450) throttleDisplay.style.color = '#00aaff';
    else throttleDisplay.style.color = '#ffffff';

    slider.value = pwm;
    throttleInput.value = pwm;

    let y = Math.round((THROTTLE_MAX - pwm) / (THROTTLE_MAX - THROTTLE_MIN) * maxTop);
    knob.style.transition = 'top 0.1s linear'; // 让同步看起来极其丝滑跟手
    knob.style.top = y + 'px';
    currentTop = y;
}
