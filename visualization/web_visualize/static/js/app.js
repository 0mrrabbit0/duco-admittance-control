/**
 * 阻抗控制可视化 - 主应用逻辑
 * 处理用户交互、数据获取和可视化渲染
 */

// ==================== 应用状态 ====================
const state = {
    m: 1.0,
    b: 1.0,
    k: 5.0,
    trajectory: [],
    poles: [],
    freqResponse: [],
    isPlaying: false,
    startTime: null,
    animationId: null
};

// ==================== DOM 元素引用 ====================
const elements = {
    // 输入控件
    inputs: {
        m: document.getElementById('input-m'),
        b: document.getElementById('input-b'),
        k: document.getElementById('input-k')
    },
    // 显示值
    displays: {
        m: document.getElementById('val-m'),
        b: document.getElementById('val-b'),
        k: document.getElementById('val-k')
    },
    // 动画元素
    massBlock: document.getElementById('mass-block'),
    springPath: document.getElementById('spring-path'),
    trajectoryLine: document.getElementById('trajectory-line'),
    timeCursor: document.getElementById('time-cursor'),
    playBtn: document.getElementById('play-btn'),
    // 图表元素
    polesContainer: document.getElementById('poles-container'),
    freqLine: document.getElementById('freq-line'),
    freqDots: document.getElementById('freq-dots'),
    // 标签页
    tabs: {
        timeBtn: document.getElementById('tab-btn-time'),
        freqBtn: document.getElementById('tab-btn-freq'),
        timeContent: document.getElementById('tab-content-time'),
        freqContent: document.getElementById('tab-content-freq')
    }
};

// ==================== 数据获取和更新 ====================

/**
 * 从后端获取计算结果并更新状态
 */
async function updateData() {
    try {
        const response = await fetch('/api/calculate', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({
                m: state.m,
                b: state.b,
                k: state.k
            })
        });

        if (!response.ok) {
            throw new Error(`HTTP error! status: ${response.status}`);
        }

        const data = await response.json();

        state.poles = data.poles;
        state.trajectory = data.trajectory;
        state.freqResponse = data.freq_response;

        // 重新渲染所有图表
        renderStaticCharts();

        // 如果没有播放动画，显示初始位置
        if (!state.isPlaying && state.trajectory.length > 0) {
            moveMass(state.trajectory[0].x);
        }

    } catch (error) {
        console.error('获取数据失败:', error);
        alert('无法连接到服务器，请确保 Flask 后端正在运行');
    }
}

// ==================== 渲染函数 ====================

/**
 * 渲染所有静态图表 (S平面极点、轨迹、频率响应)
 */
function renderStaticCharts() {
    renderPoles();
    renderTrajectory();
    renderFrequencyResponse();
}

/**
 * 渲染 S 平面极点
 */
function renderPoles() {
    elements.polesContainer.innerHTML = '';

    // 绘制连接线 (如果是复数极点)
    if (state.poles.length === 2 && state.poles[0].im !== 0) {
        const x = 50 + (state.poles[0].re / 5) * 50;
        const y1 = 50 - (state.poles[0].im / 5) * 50;
        const y2 = 50 - (state.poles[1].im / 5) * 50;

        const svg = document.createElementNS("http://www.w3.org/2000/svg", "svg");
        svg.classList.add('absolute');
        svg.style.cssText = 'position: absolute; top: 0; left: 0; width: 100%; height: 100%; pointer-events: none;';

        const line1 = document.createElementNS("http://www.w3.org/2000/svg", "line");
        line1.setAttribute('x1', `${x}%`);
        line1.setAttribute('y1', '50%');
        line1.setAttribute('x2', `${x}%`);
        line1.setAttribute('y2', `${y1}%`);
        line1.setAttribute('stroke', '#cbd5e1');
        line1.setAttribute('stroke-dasharray', '4');

        const line2 = document.createElementNS("http://www.w3.org/2000/svg", "line");
        line2.setAttribute('x1', `${x}%`);
        line2.setAttribute('y1', '50%');
        line2.setAttribute('x2', `${x}%`);
        line2.setAttribute('y2', `${y2}%`);
        line2.setAttribute('stroke', '#cbd5e1');
        line2.setAttribute('stroke-dasharray', '4');

        svg.appendChild(line1);
        svg.appendChild(line2);
        elements.polesContainer.appendChild(svg);
    }

    // 绘制极点
    state.poles.forEach(pole => {
        const x = 50 + (pole.re / 5) * 50;
        const y = 50 - (pole.im / 5) * 50;

        const poleDiv = document.createElement('div');
        poleDiv.className = 'pole';
        poleDiv.style.left = `${Math.max(0, Math.min(100, x))}%`;
        poleDiv.style.top = `${Math.max(0, Math.min(100, y))}%`;
        poleDiv.textContent = '✖';
        poleDiv.title = `极点: ${pole.re.toFixed(2)} + ${pole.im.toFixed(2)}j`;

        elements.polesContainer.appendChild(poleDiv);
    });
}

/**
 * 渲染时域轨迹曲线
 */
function renderTrajectory() {
    if (state.trajectory.length === 0) return;

    const points = state.trajectory.map(p => {
        const x = (p.t / 10) * 100;
        const y = 50 - (p.x * 40);
        return `${x},${Math.max(0, Math.min(100, y))}`;
    }).join(' ');

    elements.trajectoryLine.setAttribute('points', points);
}

/**
 * 渲染频率响应曲线
 */
function renderFrequencyResponse() {
    if (state.freqResponse.length === 0) return;

    // 绘制主曲线
    const points = state.freqResponse.map(pt => {
        // 对数刻度映射: f 范围 0.1 到 100, log10(0.1)=-1, log10(100)=2, 总范围=3
        const x = ((Math.log10(pt.f) + 1) / 3) * 100;
        const logMag = Math.log10(Math.max(1, pt.mag));
        const y = 100 - (logMag / 4) * 100;
        return `${x}%,${Math.max(0, Math.min(100, y))}%`;
    }).join(' ');

    elements.freqLine.setAttribute('points', points);

    // 绘制标记点 (显示主导项)
    elements.freqDots.innerHTML = '';

    state.freqResponse.forEach((pt, i) => {
        if (i % 10 === 0) {  // 每10个点绘制一个标记
            const x = ((Math.log10(pt.f) + 1) / 3) * 100;
            const logMag = Math.log10(Math.max(1, pt.mag));
            const y = 100 - (logMag / 4) * 100;

            // 根据主导项选择颜色
            const color = pt.dom === 'stiffness' ? '#22c55e' :
                          pt.dom === 'mass' ? '#3b82f6' : '#94a3b8';

            const circle = document.createElementNS("http://www.w3.org/2000/svg", "circle");
            circle.setAttribute('cx', `${x}%`);
            circle.setAttribute('cy', `${Math.max(0, Math.min(100, y))}%`);
            circle.setAttribute('r', '3');
            circle.setAttribute('fill', color);

            elements.freqDots.appendChild(circle);
        }
    });
}

/**
 * 移动质量块到指定位置
 * @param {number} xVal - 位移值 (通常从 1 到 0)
 */
function moveMass(xVal) {
    const baseLeft = 50;
    const scale = 150;
    const currentLeft = baseLeft + xVal * scale;

    // 更新质量块位置
    elements.massBlock.style.left = `${currentLeft}px`;

    // 更新弹簧路径
    const endX = currentLeft - 5;
    const mid = endX / 2;
    const d = `M 0 0 Q ${mid / 2} -10 ${mid} 0 T ${endX} 0`;
    elements.springPath.setAttribute('d', d);
}

// ==================== 动画控制 ====================

/**
 * 动画循环
 * @param {number} timestamp - 当前时间戳
 */
function animate(timestamp) {
    if (!state.startTime) {
        state.startTime = timestamp;
    }

    const progress = (timestamp - state.startTime) / 1000;  // 转换为秒

    // 动画结束条件
    if (progress > 10 || !state.isPlaying) {
        stopAnimation();
        return;
    }

    // 找到当前时间对应的轨迹点
    const idx = Math.min(Math.floor(progress / 0.05), state.trajectory.length - 1);
    const point = state.trajectory[idx];

    if (point) {
        moveMass(point.x);

        // 更新时间游标
        const cursorX = (point.t / 10) * 100;
        elements.timeCursor.setAttribute('x1', cursorX);
        elements.timeCursor.setAttribute('x2', cursorX);
    }

    state.animationId = requestAnimationFrame(animate);
}

/**
 * 开始播放动画
 */
function startAnimation() {
    if (state.isPlaying) return;

    state.isPlaying = true;
    state.startTime = null;
    elements.timeCursor.style.display = 'block';
    elements.playBtn.innerHTML = '↻';
    elements.playBtn.title = '重置';

    state.animationId = requestAnimationFrame(animate);
}

/**
 * 停止动画并重置
 */
function stopAnimation() {
    state.isPlaying = false;

    if (state.animationId) {
        cancelAnimationFrame(state.animationId);
        state.animationId = null;
    }

    elements.timeCursor.style.display = 'none';
    elements.playBtn.innerHTML = '▶';
    elements.playBtn.title = '播放';

    // 重置到初始位置
    if (state.trajectory.length > 0) {
        moveMass(state.trajectory[0].x);
    }
}

// ==================== 标签页切换 ====================

/**
 * 切换标签页
 * @param {string} tab - 标签页名称 ('time' 或 'freq')
 */
function switchTab(tab) {
    if (tab === 'time') {
        elements.tabs.timeContent.classList.add('active');
        elements.tabs.freqContent.classList.remove('active');
        elements.tabs.timeBtn.classList.add('active');
        elements.tabs.freqBtn.classList.remove('active');
    } else {
        elements.tabs.timeContent.classList.remove('active');
        elements.tabs.freqContent.classList.add('active');
        elements.tabs.timeBtn.classList.remove('active');
        elements.tabs.freqBtn.classList.add('active');
    }
}

// ==================== 事件监听器 ====================

/**
 * 设置所有事件监听器
 */
function setupEventListeners() {
    // 参数滑块变化
    ['m', 'b', 'k'].forEach(key => {
        elements.inputs[key].addEventListener('input', (e) => {
            const val = parseFloat(e.target.value);
            state[key] = val;
            elements.displays[key].textContent = val.toFixed(1);
            updateData();
        });
    });

    // 播放/停止按钮
    elements.playBtn.addEventListener('click', () => {
        if (state.isPlaying) {
            stopAnimation();
        } else {
            startAnimation();
        }
    });

    // 标签页按钮
    elements.tabs.timeBtn.addEventListener('click', () => switchTab('time'));
    elements.tabs.freqBtn.addEventListener('click', () => switchTab('freq'));
}

// ==================== 初始化 ====================

/**
 * 应用初始化
 */
function init() {
    console.log('🚀 阻抗控制可视化应用启动...');

    setupEventListeners();
    updateData();  // 加载初始数据

    console.log('✅ 初始化完成');
}

// 页面加载完成后初始化
if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', init);
} else {
    init();
}
