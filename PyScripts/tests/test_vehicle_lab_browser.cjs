// Optional browser QA. Every hardware reply is simulated; no real ports/cameras.
const { chromium } = require('playwright');
const { execFileSync } = require('child_process');
const fs = require('fs'), path = require('path'), assert = require('node:assert/strict');
const root = path.resolve(__dirname,'..');
const fixture = JSON.parse(execFileSync(process.env.PYTHON || 'python',['-X','utf8','-B','-c',
    "import json,tempfile;from pathlib import Path;from flask import Flask,render_template;from PyScripts.vehicle_state.profile import ProfileStore;from PyScripts.vehicle_state.service import VehicleLab;p=Path('PyScripts').resolve();a=Flask('lab',template_folder=str(p/'templates'),static_folder=str(p/'static'));c=a.test_request_context('/');c.push();lab=VehicleLab(ProfileStore(Path(tempfile.gettempdir())/'uncreated-lab-fixture-profile.json'),p,lambda _:None);print(json.dumps({'html':render_template('vehicle_lab.html'),'state':lab.status()}))"],
    {encoding:'utf8',cwd:path.resolve(root,'..')}));
(async()=>{
    const browser=await chromium.launch({channel:'msedge',headless:true});
    try{
        const page=await browser.newPage({viewport:{width:1440,height:1100}}),errors=[],commands=[];
        const state=fixture.state;
        page.on('pageerror',e=>errors.push(e.message));
        await page.route('http://lab.test/**',async route=>{
            const url=new URL(route.request().url());
            if(url.pathname==='/')return route.fulfill({contentType:'text/html',body:fixture.html});
            if(url.pathname.startsWith('/static/'))return route.fulfill({contentType:url.pathname.endsWith('.css')?'text/css':'text/javascript',body:fs.readFileSync(path.join(root,url.pathname.slice(1)),'utf8')});
            if(url.pathname==='/vehicle-lab/status')return route.fulfill({json:state});
            const data=route.request().postDataJSON();commands.push({path:url.pathname,data});
            if(url.pathname==='/vehicle-lab/command'){
                state.request={status:'pending',action:data.action};state.blocking=true;
                return route.fulfill({json:state});
            }
            if(url.pathname==='/vehicle-lab/profile'){
                Object.assign(state.profile,data);return route.fulfill({json:state});
            }
            if(url.pathname==='/vehicle-lab/channels'){
                state.channels=data;return route.fulfill({json:state});
            }
            if(url.pathname==='/vehicle-lab/actuator/point')return route.fulfill({json:state});
            return route.fulfill({status:404});
        });
        await page.goto('http://lab.test/');
        await page.waitForFunction(()=>document.getElementById('lab-health').textContent.includes('时钟'));
        assert.equal(await page.locator('[name=imu_yaw_sign]').inputValue(),'-1');
        assert.equal(await page.locator('[name=line_pitch_m]').inputValue(),'');
        assert.equal(await page.locator('#value-y').innerText(),'—');
        await page.locator('#sensor-channels [name=imu]').uncheck();
        await page.locator('#sensor-channels [name=camera]').uncheck();
        await page.locator('#sensor-channels button').click();
        await page.waitForTimeout(200);
        assert.deepEqual(commands.find(c=>c.path==='/vehicle-lab/channels').data,{line:true,imu:false,camera:false});
        assert.equal(await page.locator('#sensor-channels [name=imu]').isChecked(),false);
        await page.locator('[name=line_pitch_m]').fill('8');
        await page.waitForTimeout(600);
        assert.equal(await page.locator('[name=line_pitch_m]').inputValue(),'8'); // Polls preserve edits.
        await page.locator('#geometry-form button').click();
        await page.waitForTimeout(200);
        const saved=commands.find(c=>c.path==='/vehicle-lab/profile').data.geometry;
        assert.equal(saved.line_pitch_m,.008);assert.equal(saved.line_x_m,null);assert.deepEqual(saved.imu_axes,[1,-2,-3]);
        await page.locator('#lab-start').click();
        await page.waitForFunction(()=>document.getElementById('lab-message').textContent.includes('等待固件'));
        assert.ok(await page.locator('#lab-zero').isDisabled());
        state.active=state.fresh=true;state.request={status:'confirmed'};
        state.raw={line:{mask:24,raw_mask:24,center_channel:3.5,reason:'valid'},imu_ready:true};
        state.encoder_sample={session:1,epoch:0,count:3800};
        await page.waitForFunction(()=>!document.getElementById('lab-zero').disabled);
        assert.equal(await page.locator('#line-probes .hit').count(),2);
        assert.ok((await page.locator('#line-position').innerText()).includes('4.5'));
        assert.ok(await page.locator('#geometry-form button').isDisabled());
        await page.locator('#encoder-calibration summary').click();
        await page.locator('#encoder-start').click();
        state.encoder_sample={session:1,epoch:1,count:10};
        await page.waitForFunction(()=>document.getElementById('encoder-current').textContent==='10');
        assert.ok(await page.locator('#encoder-end').isDisabled());
        state.encoder_sample={session:1,epoch:1,count:3800};
        await page.waitForFunction(()=>document.getElementById('encoder-current').textContent==='3800');
        await page.locator('#encoder-start').click();
        state.encoder_sample={session:1,epoch:1,count:1800};
        await page.waitForFunction(()=>document.getElementById('encoder-current').textContent==='1800');
        await page.locator('#encoder-end').click();
        await page.locator('#encoder-distance').fill('1000');
        await page.locator('#encoder-apply').click();
        assert.equal(await page.locator('[name=meters_per_count]').inputValue(),'0.5');
        assert.equal(await page.locator('[name=encoder_sign]').inputValue(),'-1');
        assert.ok(await page.locator('#geometry-save').isDisabled());
        assert.ok(await page.locator('#camera-file').isDisabled());
        await page.locator('#lab-stop').click();
        await page.waitForFunction(()=>document.getElementById('lab-message').textContent.includes('等待固件'));
        assert.ok(await page.locator('#geometry-save').isDisabled());
        state.active=state.fresh=state.blocking=false;state.request={status:'confirmed'};
        state.encoder_sample=null;
        await page.waitForFunction(()=>!document.getElementById('lab-start').disabled);
        await page.locator('#geometry-save').click();
        await page.waitForFunction(()=>document.getElementById('geometry-result').textContent.includes('已保存'));
        const measured=commands.filter(c=>c.path==='/vehicle-lab/profile').at(-1).data.geometry;
        assert.equal(measured.meters_per_count,.0005);
        assert.equal(measured.encoder_sign,-1);
        const cameraInput = page.locator('#camera-file');
        await cameraInput.setInputFiles({name:'ground.json',mimeType:'application/json',buffer:Buffer.from('null')});
        await page.waitForFunction(()=>document.getElementById('camera-import-result').textContent.includes('请选择'));
        assert.ok(!commands.some(c=>c.path==='/vehicle-lab/profile' && Object.hasOwn(c.data,'camera')));
        const camera = {image_size:[640,480],validation_max_m:.012,latency_ms:null};
        await cameraInput.setInputFiles({name:'ground.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify(camera))});
        await page.waitForFunction(()=>document.getElementById('camera-import-result').textContent.includes('已保存'));
        assert.ok((await page.locator('#camera-calibration').textContent()).includes('待填写实测曝光延迟'));
        assert.ok(await page.locator('#actuator-save').isDisabled());
        state.manual_point={request_id:42,pulse_us:1440};
        await page.waitForFunction(()=>document.getElementById('actuator-point-status').textContent.includes('1440'));
        await page.locator('#wheel-angle').fill('-5');
        state.manual_point={request_id:43,pulse_us:1430};
        await page.waitForFunction(()=>document.getElementById('actuator-point-status').textContent.includes('重新测量'));
        assert.ok(await page.locator('#actuator-save').isDisabled());
        await page.locator('#wheel-angle').fill('-6');
        await page.locator('#actuator-save').click();
        await page.waitForFunction(()=>document.getElementById('lab-message').textContent.includes('转角测点已保存'));
        assert.deepEqual(commands.filter(c=>c.path==='/vehicle-lab/actuator/point').at(-1).data,
            {angle_deg:-6,pulse_us:1430,request_id:43});
        await page.evaluate(()=>scrollTo(0,0));
        if(process.argv[2])await page.screenshot({path:process.argv[2],fullPage:true});
        await page.setViewportSize({width:390,height:844});
        assert.ok(await page.evaluate(()=>document.documentElement.scrollWidth<=innerWidth+1));
        assert.deepEqual(errors,[]);
        console.log('Vehicle lab browser checks passed.');
    }finally{await browser.close();}
})().catch(e=>{console.error(e);process.exitCode=1;});
