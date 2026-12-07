/**
 * Small browser side trajectory runner for the light_urdf demo robot.
 *
 * It deliberately uses PoseController so manual joint sliders, animation
 * playback and these demo trajectories all update the same model state.
 */
export class LightRobotDemoController {
    constructor(app) {
        this.app = app;
        this.model = null;
        this.playing = false;
        this.loop = true;
        this.speed = 1;
        this.trajectoryName = 'wave';
        this.trajectory = [];
        this.segmentIndex = 0;
        this.segmentStartedAt = 0;
        this.frameRequest = null;
        this.lastPose = null;
        this.status = '等待加载 light_urdf';
        this.remoteSource = null;
        this.remotePose = null;
        this.remoteTrajectory = '';
        this.mode = 'page';

        this.panel = document.getElementById('light-simulation-panel');
        this.bindUI();
        this.connectRemoteControl();
        this.updateModeControls();
    }

    bindUI() {
        document.getElementById('toggle-light-simulation-panel')?.addEventListener('click', () => {
            this.setMode(this.mode === 'page' ? 'receive' : 'page');
        });
        this.panel?.querySelector('[data-light-action="load"]')?.addEventListener('click', () => this.load());
        this.panel?.querySelector('[data-light-action="play"]')?.addEventListener('click', () => this.toggle());
        this.panel?.querySelector('[data-light-action="reset"]')?.addEventListener('click', () => this.reset());
        this.panel?.querySelector('[data-light-action="loop"]')?.addEventListener('click', (event) => {
            this.loop = !this.loop;
            event.currentTarget.classList.toggle('active', this.loop);
            event.currentTarget.textContent = this.loop ? '循环：开' : '循环：关';
        });
        this.panel?.querySelector('[data-light-field="trajectory"]')?.addEventListener('change', (event) => {
            this.trajectoryName = event.target.value;
            if (this.model) this.prepareTrajectory();
        });
        this.panel?.querySelector('[data-light-field="speed"]')?.addEventListener('input', (event) => {
            this.speed = Number(event.target.value);
            const output = this.panel?.querySelector('[data-light-value="speed"]');
            if (output) output.textContent = `${this.speed.toFixed(1)}x`;
        });
    }

    setMode(mode) {
        this.mode = mode === 'receive' ? 'receive' : 'page';
        if (this.playing) this.pause();
        this.updateModeControls();
        if (this.mode === 'receive') {
            this.setStatus(this.remotePose ? '纯接收仿真 · 等待 Python 轨迹帧' : '纯接收仿真 · 等待 Python 控制服务');
        } else {
            this.setStatus('页面控制 · 可播放内置轨迹');
        }
    }

    updateModeControls() {
        const receiveMode = this.mode === 'receive';
        ['play', 'reset', 'loop'].forEach((action) => {
            const button = this.panel?.querySelector(`[data-light-action="${action}"]`);
            if (button) button.disabled = receiveMode;
        });
        ['trajectory', 'speed'].forEach((field) => {
            const control = this.panel?.querySelector(`[data-light-field="${field}"]`);
            if (control) control.disabled = receiveMode;
        });
        document.querySelectorAll('#joint-controls input, #joint-controls button, #reset-joints-btn')
            .forEach((control) => { control.disabled = receiveMode; });
        const modeLabel = this.panel?.querySelector('[data-light-mode-label]');
        if (modeLabel) modeLabel.textContent = receiveMode ? '纯接收仿真' : '页面控制';
        const modeButton = document.getElementById('toggle-light-simulation-panel');
        if (modeButton) {
            modeButton.classList.toggle('active', receiveMode);
            const text = modeButton.querySelector('.tool-button-text');
            if (text) text.textContent = receiveMode ? '仿真模式' : '控制模式';
            modeButton.setAttribute('aria-pressed', String(receiveMode));
            modeButton.title = receiveMode ? '当前为仿真模式，点击切换到控制模式' : '当前为控制模式，点击切换到仿真模式';
        }
        this.panel?.classList.toggle('light-receive-mode', receiveMode);
    }

    setStatus(text) {
        this.status = text;
        const node = this.panel?.querySelector('[data-light-status]');
        if (node) node.textContent = text;
    }

    setModel(model) {
        this.model = model?.joints ? model : null;
        if (!this.model) return;
        this.prepareTrajectory();
        this.setStatus(`已连接 ${this.model.name || 'light robot'} · 7关节控制就绪`);
    }

    connectRemoteControl() {
        if (typeof EventSource === 'undefined') return;
        const url = globalThis.LIGHT_ROBOT_CONTROL_URL || 'http://127.0.0.1:8765/events';
        this.remoteSource = new EventSource(url);
        this.remoteSource.onopen = () => {
            if (this.mode === 'receive') this.setStatus('纯接收仿真 · Python 控制服务已连接');
        };
        this.remoteSource.onmessage = (event) => {
            try {
                const message = JSON.parse(event.data);
                if (message.type === 'pose') this.followRemotePose(message);
            } catch (error) {
                console.warn('Invalid Python trajectory frame:', error);
            }
        };
        this.remoteSource.onerror = () => {
            if (this.mode === 'receive' && !this.remotePose) this.setStatus('等待 Python 控制服务（8765）');
        };
    }

    followRemotePose(message) {
        if (!this.model || this.mode !== 'receive') return;
        if (this.playing) this.pause();
        this.remotePose = message.joints || {};
        this.remoteTrajectory = message.trajectory || 'python';
        this.applyPose(this.remotePose);
        this.setStatus(`Python 跟随中 · ${this.remoteTrajectory} · ${message.sequence ?? '-'}`);
    }

    async load() {
        try {
            this.setStatus('正在加载 light_urdf 和 STL…');
            const meshNames = ['base_link', 'Link_1', 'Link_2', 'Link_3', 'Link_4', 'Link_5', 'Link_6', 'Link_7'];
            const [urdfResponse, ...meshResponses] = await Promise.all([
                fetch('./light_urdf/robot.urdf'),
                ...meshNames.map((name) => fetch(`./light_urdf/meshes/${name}.stl`))
            ]);
            if (!urdfResponse.ok || meshResponses.some((response) => !response.ok)) {
                throw new Error('找不到 public/light_urdf 资源');
            }

            const urdfFile = new File([await urdfResponse.text()], 'robot.urdf', { type: 'application/xml' });
            this.app.fileHandler.fileMap.clear();
            this.app.fileHandler.fileMap.set('light_urdf/robot.urdf', urdfFile);
            for (let index = 0; index < meshNames.length; index += 1) {
                const meshFile = new File([await meshResponses[index].arrayBuffer()], `${meshNames[index]}.stl`);
                this.app.fileHandler.fileMap.set(`light_urdf/meshes/${meshNames[index]}.stl`, meshFile);
            }
            await this.app.fileHandler.loadFile(urdfFile);
        } catch (error) {
            console.error('Failed to load light_urdf:', error);
            this.setStatus(`加载失败：${error.message}`);
        }
    }

    getJointNames() {
        return Array.from(this.model?.joints?.values() || [])
            .filter((joint) => joint.type !== 'fixed')
            .map((joint) => joint.name);
    }

    pose(values = {}) {
        const result = {};
        this.getJointNames().forEach((name) => {
            const joint = this.model.joints.get(name);
            result[name] = Math.max(joint.limits?.lower ?? -Math.PI, Math.min(joint.limits?.upper ?? Math.PI, values[name] ?? 0));
        });
        return result;
    }

    prepareTrajectory() {
        const p = (values) => this.pose(values);
        const home = p({});
        const trajectories = {
            wave: [
                [home, 900],
                [p({ Joint_1: -0.75, Joint_2: -0.35, Joint_3: 0.55, Joint_4: 0.35, Joint_5: -0.35, Joint_6: -0.35, Joint_7: 0.35 }), 700],
                [p({ Joint_1: 0.75, Joint_2: -0.35, Joint_3: 0.55, Joint_4: 0.35, Joint_5: 0.35, Joint_6: -0.35, Joint_7: 0.35 }), 700],
                [p({ Joint_1: -0.75, Joint_2: -0.35, Joint_3: 0.55, Joint_4: 0.35, Joint_5: -0.35, Joint_6: -0.35, Joint_7: 0.35 }), 700],
                [home, 900]
            ],
            scan: [
                [home, 900],
                [p({ Joint_1: -1.15, Joint_2: -0.55, Joint_3: 0.75, Joint_4: -0.35, Joint_5: -0.65, Joint_6: -0.75, Joint_7: 0.15 }), 1100],
                [p({ Joint_1: 0, Joint_2: -0.15, Joint_3: 0.35, Joint_4: 0.15, Joint_5: 0, Joint_6: -0.45, Joint_7: 0.75 }), 1100],
                [p({ Joint_1: 1.15, Joint_2: -0.55, Joint_3: 0.75, Joint_4: -0.35, Joint_5: 0.65, Joint_6: -0.75, Joint_7: 0.15 }), 1100],
                [home, 1100]
            ],
            nod: [
                [home, 900],
                [p({ Joint_2: -0.25, Joint_3: 0.45, Joint_4: 0.9, Joint_6: -0.35 }), 600],
                [p({ Joint_2: 0.35, Joint_3: -0.15, Joint_4: -0.6, Joint_6: -0.35 }), 600],
                [p({ Joint_2: -0.25, Joint_3: 0.45, Joint_4: 0.9, Joint_6: -0.35 }), 600],
                [home, 900]
            ]
        };
        this.trajectory = trajectories[this.trajectoryName] || trajectories.wave;
        this.segmentIndex = 0;
        this.lastPose = this.trajectory[0]?.[0] || home;
        if (!this.playing) this.applyPose(this.lastPose);
    }

    applyPose(values) {
        this.lastPose = values;
        this.app.poseController?.applyPose(values, { source: 'light-trajectory' });
    }

    toggle() {
        if (!this.model) {
            this.load();
            return;
        }
        if (this.playing) this.pause();
        else this.play();
    }

    play() {
        if (!this.model || this.playing) return;
        if (!this.trajectory.length) this.prepareTrajectory();
        this.playing = true;
        this.segmentStartedAt = performance.now();
        this.updateButton();
        this.setStatus(`运行中 · ${this.trajectoryName}`);
        this.frameRequest = requestAnimationFrame((now) => this.tick(now));
    }

    pause() {
        this.playing = false;
        if (this.frameRequest) cancelAnimationFrame(this.frameRequest);
        this.frameRequest = null;
        this.updateButton();
        this.setStatus('已暂停，可继续播放');
    }

    reset() {
        this.pause();
        this.prepareTrajectory();
        this.setStatus('已回到初始姿态');
    }

    tick(now) {
        if (!this.playing || !this.model) return;
        const [target, duration] = this.trajectory[this.segmentIndex];
        const from = this.segmentIndex === 0 ? this.lastPose : this.trajectory[this.segmentIndex - 1][0];
        const progress = Math.min(1, (now - this.segmentStartedAt) * this.speed / duration);
        const eased = progress * progress * (3 - 2 * progress);
        const pose = {};
        Object.keys(target).forEach((name) => {
            pose[name] = from[name] + (target[name] - from[name]) * eased;
        });
        this.applyPose(pose);
        if (progress >= 1) {
            this.segmentIndex += 1;
            if (this.segmentIndex >= this.trajectory.length) {
                if (!this.loop) {
                    this.applyPose(this.trajectory[this.trajectory.length - 1][0]);
                    this.pause();
                    this.setStatus('轨迹完成');
                    return;
                }
                this.segmentIndex = 0;
            }
            this.segmentStartedAt = now;
        }
        this.frameRequest = requestAnimationFrame((nextNow) => this.tick(nextNow));
    }

    updateButton() {
        const button = this.panel?.querySelector('[data-light-action="play"]');
        if (button) button.textContent = this.playing ? '暂停' : '播放';
    }
}
