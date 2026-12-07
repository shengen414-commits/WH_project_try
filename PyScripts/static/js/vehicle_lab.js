/* Single-flight observation polling; commands never imply hardware confirmation. */
(() => {
    const $ = id => document.getElementById(id);
    let state, initialized = false, busy = false, history = [], errorUntil = 0;
    let generation = 0, statusAt = -Infinity;
    let encoderStart = null, encoderEnd = null, angleReference = null;
    function message(text) { $('lab-message').textContent = text; }
    async function api(path, body) {
        const controller = new AbortController();
        const timer = setTimeout(() => controller.abort(), 4000);
        try {
            const response = await fetch(path, {method: body ? 'POST' : 'GET', cache:'no-store', signal:controller.signal,
                headers: body ? {'Content-Type':'application/json'} : {}, body:body ? JSON.stringify(body) : undefined});
            const data = await response.json();
            if (!response.ok) throw new Error(data.error || `HTTP ${response.status}`);
            return data;
        } finally { clearTimeout(timer); }
    }
    function number(value, scale=1, digits=1) { return Number.isFinite(value) ? (value*scale).toFixed(digits) : '—'; }
    function currentEncoder() {
        return performance.now()-statusAt < 1100 ? state?.encoder_sample : null;
    }
    function sameEncoderRun(a, b) {
        return a && b && a.session === b.session && a.epoch === b.epoch;
    }
    function encoderMeasurement() {
        const distance = $('encoder-distance').valueAsNumber;
        if (!encoderStart || !encoderEnd || !Number.isFinite(distance) || distance <= 0) return null;
        // Firmware counts are signed 32-bit and can cross the end of that range.
        const delta = (encoderEnd.count-encoderStart.count) | 0;
        if (!delta) return null;
        return { delta, mmPerCount: distance/Math.abs(delta), sign: Math.sign(delta) };
    }
    function renderEncoder() {
        const sample = currentEncoder();
        const measurement = encoderMeasurement();
        $('encoder-current').textContent = sample?.count ?? '—';
        $('encoder-start-value').textContent = encoderStart?.count ?? '—';
        $('encoder-end-value').textContent = encoderEnd?.count ?? '—';
        $('encoder-start').disabled = busy || !sample;
        $('encoder-end').disabled = busy || !sameEncoderRun(sample, encoderStart);
        $('encoder-apply').disabled = busy || !measurement;
        const result = $('encoder-result');
        if (measurement) {
            result.textContent = `计数变化 ${measurement.delta}，${Number(measurement.mmPerCount.toPrecision(8))} mm/计数，前进方向 ${measurement.sign === 1 ? '+1' : '−1'}。`;
        } else if (encoderEnd) {
            result.textContent = encoderEnd.count === encoderStart.count
                ? '两次计数相同，请检查编码器并重新手推。' : '请输入大于零的实测距离。';
        } else if (encoderStart) {
            result.textContent = sameEncoderRun(sample, encoderStart)
                ? '沿直线向前手推，停稳后记录终点。' : '需要同一轮联合观察的计数。若已重新启动或设备重启，请重记起点。';
        } else {
            result.textContent = sample ? '车辆停稳后记录起点。' : '等待联合观察中的编码器数据。';
        }
    }
    function matchingPoint(a, b) {
        return a && b && a.request_id === b.request_id && a.pulse_us === b.pulse_us;
    }
    function renderControls() {
        if (!state) return;
        $('lab-start').disabled = busy || state.blocking;
        $('lab-zero').disabled = busy || !state.fresh || state.request.status === 'pending';
        $('lab-stop').disabled = busy || !state.blocking;
        $('sensor-channels').querySelector('button').disabled = busy;
        $('geometry-save').disabled = busy || state.blocking;
        $('geometry-result').textContent = state.blocking ? '退出联合观察并等待固件确认后可保存。' :
            ($('geometry-result').dataset.feedback || '');
        $('camera-file').disabled = busy || state.blocking;
        $('clear-points').disabled = busy || state.blocking || (!state.profile.actuator.points.length &&
            !Object.keys(state.profile.actuator.endpoints || {}).length);
        $('actuator-preview').disabled = busy;
        $('actuator-save').disabled = busy || !matchingPoint(angleReference, state.manual_point);
        const point = state.manual_point;
        $('actuator-point-status').textContent = point
            ? `已确认 ${point.pulse_us} μs。${angleReference && !matchingPoint(angleReference, point) ? '脉宽命令已变化，请重新测量并填写角度。' : ''}`
            : '等待手动舵机模式及固件确认的脉宽。';
        renderEncoder();
    }
    function draw(s) {
        const now = s.time_s;
        history.push([now, s.valid ? s.lateral_error_m : null]);
        history = history.filter(p => p[0] > now-20).slice(-100);
        const canvas = $('state-chart'), c = canvas.getContext('2d'), w = canvas.width, h = canvas.height;
        c.clearRect(0,0,w,h); c.font='16px sans-serif'; c.fillStyle='#9badba';
        c.fillText('横向偏差 mm · 最近20秒 · 无效状态留空',20,25);
        const extent = Math.max(50,...history.map(p => p[1] === null ? 0 : Math.abs(p[1]*1000)*1.2));
        for (const value of [-extent,0,extent]) {
            const y=125-value/extent*75; c.strokeStyle='#344653';c.beginPath();c.moveTo(60,y);c.lineTo(w-10,y);c.stroke();c.fillText(value.toFixed(0),5,y+5);
        }
        c.strokeStyle='#75dbcf';c.lineWidth=2;c.beginPath();let open=false;
        for(const [t,y] of history){if(y===null){open=false;continue;}const x=60+(t-now+20)/20*(w-70),cy=125-y*1000/extent*75;if(open)c.lineTo(x,cy);else c.moveTo(x,cy);open=true;}c.stroke();
    }
    function render(data) {
        state=data;statusAt=performance.now();const s=data.state;
        if(!initialized&&data.channels)for(const [key,value]of Object.entries(data.channels))$('sensor-channels').elements[key].checked=value;
        if (!busy && Date.now() > errorUntil) message(data.request.status==='pending'?'命令已发送，等待固件确认':data.request.status==='timeout'?'未收到固件确认，请检查版本后退出重试':data.request.reason|| (data.fresh?'固件已确认联合观察，动力中位':'尚未启动联合观察'));
        $('lab-health').textContent=`观察：${data.fresh?'在线':'未就绪'} ｜ 时钟误差界限：${number(data.clock.uncertainty_ms)}ms ｜ 丢包 ${data.sequence_gaps} ｜ 无效帧 ${data.invalid_frames}`;
        const line=data.raw.line||{};
        $('line-probes').replaceChildren(...Array.from({length:8},(_,i)=>{const node=document.createElement('span');node.textContent=i===7?'CH8（仅诊断）':`CH${i+1}`;node.className=line.mask>=0&&(line.mask&(1<<i))?'hit':'';return node;}));
        const lineReasons={valid:'1～4个连续探头命中',waiting:'0个命中，等待胶带，暂无位置',lost:'未检测到胶带',all_active:'参与控制的探头全命中',multiple_segments:'多个分离线段',too_wide:'命中超过四个探头',disabled:'巡线调试已关闭',stale:'数据过期'};
        $('line-position').textContent=`探头命中：${lineReasons[line.reason]||'等待数据'} ｜ 中心通道 ${Number.isFinite(line.center_channel)?(line.center_channel+1).toFixed(1):'—'}，目标4.5。探头间距未标定也可以先核对通道顺序。`;
        $('value-y').textContent=number(s.lateral_error_m,1000);
        $('value-heading').textContent=number(s.heading_error_rad,180/Math.PI);
        $('value-yaw').textContent=number(s.yaw_rate_rad_s,180/Math.PI);
        $('value-speed').textContent=number(s.speed_m_s,1,3);
        $('state-quality').textContent=Number.isFinite(s.lateral_error_m)?`${s.valid?'状态有效（仍仅用于观察）':'状态未就绪/不确定度过大'} ｜ 横向σ ${number(s.sigma_y_m,1000)}mm，方向σ ${number(s.sigma_heading_rad,180/Math.PI)}° ｜ 延迟回放 ${s.delayed_replays} ｜ 异常观测拒绝 ${s.rejected_updates}`:'等待已标定的有效观测；当前不输出毫米位置或方向估计。';
        const labels={line_pitch_m:'探头间距',line_x_m:'探头前后位置',line_y_m:'探头左右位置',meters_per_count:'编码器距离比例',encoder_sign:'编码器前进方向',wheelbase_m:'轴距'};
        $('missing-calibration').textContent=data.profile_error||`未标定：${data.missing_geometry.map(key=>labels[key]||key).join('、')||'安装尺寸已填写'}。横向速度未估计；侧滑明显时需要升级模型。`;
        $('raw-state').textContent=JSON.stringify({raw:data.raw,clock:data.clock,state:s,latency:data.latency,record:data.record},null,2);
        if(data.latency)$('lab-health').textContent+=` ｜ 输入排队 ${number(data.latency.queue_delay_ms)}ms ｜ 处理 ${number(data.latency.processing_ms)}ms ｜ 积压丢弃 ${data.latency.input_drops+data.latency.stale_inputs} ｜ 写盘排队 ${data.record.queue_depth||0} ｜ 存储丢弃 ${data.record.drops}`;
        const cameraCalibration = data.profile.camera;
        $('camera-calibration').textContent = cameraCalibration
            ? `地面标定已保存 · ${cameraCalibration.image_size.join(' × ')} · 验证误差 ${number(cameraCalibration.validation_max_m,1000)} mm · ${cameraCalibration.latency_ms == null ? '待填写实测曝光延迟' : `曝光延迟 ${number(cameraCalibration.latency_ms)} ms`}`
            : '待导入左相机标定文件。';
        $('camera-status').textContent=`${data.vision.reason} ｜ 图像偏差 ${number(data.vision.pixel_error)}px ｜ 置信度 ${number(data.vision.confidence)} ｜ 画面年龄 ${number(data.vision.frame_age_ms)}ms`;
        const preview=data.preview_available&&data.active&&data.vision.frame_age_ms<250;
        $('camera-preview').hidden=!preview;
        if(preview)$('camera-preview').src=`/vehicle-lab/image?t=${Date.now()}`;
        $('actuator-ready').textContent=data.actuator_reason;
        $('actuator-points').replaceChildren(...data.profile.actuator.points.slice().sort((a,b)=>a.pulse_us-b.pulse_us).map(p=>{const tr=document.createElement('tr');for(const v of [p.pulse_us,p.angle_deg]){const td=document.createElement('td');td.textContent=v;tr.appendChild(td);}return tr;}));
        $('trace-download').hidden=!data.record.done||!data.record.path;
        if(!initialized){const f=$('geometry-form'),g=data.profile.geometry;for(const [key,value]of Object.entries(g)){if(!f.elements[key])continue;f.elements[key].value=value===null?'':Array.isArray(value)?value.join(','):key.endsWith('_m')||key==='meters_per_count'?value*1000:value;}initialized=true;}
        renderControls();
        draw(s);
    }
    async function perform(path, body, feedback = message) {
        if (busy || !initialized) return null;
        busy = true;
        generation++;
        renderControls();
        feedback('正在提交…');
        try {
            const data = await api(path, body);
            if (data.profile) render(data);
            if (feedback === message) {
                errorUntil = 0;
                message(data.request?.status === 'pending' ? '命令已发送，等待固件确认' :
                    data.request?.reason || '操作已提交。');
            }
            return data;
        } catch (error) {
            if (feedback === message) errorUntil = Date.now()+5000;
            feedback(error.message);
            return null;
        } finally {
            busy = false;
            renderControls();
        }
    }
    for(const button of document.querySelectorAll('[data-action]'))button.addEventListener('click',()=>perform('/vehicle-lab/command',{action:button.dataset.action}));
    $('sensor-channels').addEventListener('submit',e=>{e.preventDefault();const form=e.target;perform('/vehicle-lab/channels',Object.fromEntries(['line','imu','camera'].map(key=>[key,form.elements[key].checked])));});
    function geometryFeedback(text) {
        $('geometry-result').dataset.feedback = text;
        renderControls();
    }
    $('encoder-start').addEventListener('click', () => {
        const sample = currentEncoder();
        if (sample) {
            encoderStart = sample;
            encoderEnd = null;
        }
        renderEncoder();
    });
    $('encoder-end').addEventListener('click', () => {
        const sample = currentEncoder();
        if (sameEncoderRun(sample, encoderStart)) encoderEnd = sample;
        renderEncoder();
    });
    $('encoder-distance').addEventListener('input', renderEncoder);
    $('encoder-apply').addEventListener('click', () => {
        const measurement = encoderMeasurement();
        if (!measurement) return;
        const f = $('geometry-form');
        f.elements.meters_per_count.value = Number(measurement.mmPerCount.toPrecision(8));
        f.elements.encoder_sign.value = measurement.sign;
        geometryFeedback('已填入测量结果，请保存安装参数。');
    });
    $('geometry-form').addEventListener('input', () => geometryFeedback('有待保存的修改。'));
    $('geometry-form').addEventListener('submit', async e => {
        e.preventDefault();
        if (!initialized || $('geometry-save').disabled) return;
        const f = e.target, geometry = {};
        for (const key of Object.keys(state.profile.geometry)) {
            const text = f.elements[key].value.trim();
            geometry[key] = text === '' ? null : key === 'imu_axes' ? text.split(/[,，]/).map(Number) :
                key.endsWith('_m') || key === 'meters_per_count' ? Number(text)/1000 : Number(text);
        }
        if (await perform('/vehicle-lab/profile', {geometry}, geometryFeedback)) geometryFeedback('安装参数已保存。');
    });
    $('wheel-angle').addEventListener('input', () => {
        angleReference = state?.manual_point ?? null;
        renderControls();
    });
    $('actuator-form').addEventListener('submit', async e => {
        e.preventDefault();
        if ($('actuator-save').disabled) return;
        if (await perform('/vehicle-lab/actuator/point', {...angleReference, angle_deg:$('wheel-angle').valueAsNumber})) {
            $('wheel-angle').value = '';
            angleReference = null;
            renderControls();
            message('转角测点已保存。');
        }
    });
    $('clear-points').addEventListener('click',()=>perform('/vehicle-lab/actuator/clear',{}));
    $('preview-form').addEventListener('submit',async e=>{e.preventDefault();const result=$('preview-result');const data=await perform('/vehicle-lab/actuator/preview',{angle_deg:$('preview-angle').valueAsNumber},text=>result.textContent=text);if(data)result.textContent=`预计脉宽 ${data.pulse_us} μs。`;});
    $('camera-file').addEventListener('change', async e => {
        const file = e.target.files[0];
        if (!file) return;
        const feedback = text => $('camera-import-result').textContent = text;
        try {
            if (file.size > 32768) throw new Error('文件超过 32 KiB');
            const camera = JSON.parse(await file.text());
            if (!camera || typeof camera !== 'object' || Array.isArray(camera)) throw new Error('请选择地面标定 JSON 文件');
            if (await perform('/vehicle-lab/profile', {camera}, feedback)) feedback('相机标定已保存。');
        } catch (error) {
            feedback(`无法读取相机标定文件：${error.message}`);
        } finally {
            e.target.value = '';
        }
    });
    async function poll() {
        const ticket = generation;
        try {
            if (!busy) {
                const data = await api('/vehicle-lab/status');
                if (ticket === generation) render(data);
            }
        } catch (error) {
            if (ticket === generation) {
                statusAt = -Infinity;
                renderControls();
                message(`状态读取失败：${error.message}`);
            }
        } finally {
            setTimeout(poll, 500);
        }
    }
    poll();
})();
