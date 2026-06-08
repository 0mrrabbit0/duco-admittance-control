from flask import Flask, render_template_string, request, jsonify
import math

app = Flask(__name__)

# ==========================================
# 前端 HTML/JS/CSS 代码 (内置于 Python 中)
# 修复了 CDN 为国内源，并增加了 CSS 兜底
# ==========================================
HTML_TEMPLATE = """
<!DOCTYPE html>
<html lang="zh-CN">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>阻抗控制可视化 (单文件版)</title>
    <!-- 使用国内 BootCDN 加速 Tailwind 和 Lucide -->
    <script src="https://cdn.bootcdn.net/ajax/libs/tailwindcss/3.3.3/tailwind.min.js"></script>
    <script src="https://cdn.bootcdn.net/ajax/libs/lucide/0.263.1/lucide.min.js"></script>
    
    <!-- Emoji Favicon -->
    <link rel="icon" href="data:image/svg+xml,<svg xmlns=%22http://www.w3.org/2000/svg%22 viewBox=%220 0 100 100%22><text y=%22.9em%22 font-size=%2290%22>📉</text></svg>">
    
    <style>
        /* 核心样式兜底 (防止 Tailwind 加载失败导致动画失效) */
        .absolute { position: absolute !important; }
        .relative { position: relative !important; }
        
        /* Slider 样式优化 */
        input[type=range] { -webkit-appearance: none; width: 100%; background: transparent; }
        input[type=range]::-webkit-slider-thumb {
            -webkit-appearance: none; height: 16px; width: 16px; border-radius: 50%;
            background: #2563eb; cursor: pointer; margin-top: -6px; 
            box-shadow: 0 1px 3px rgba(0,0,0,0.3);
        }
        input[type=range]::-webkit-slider-runnable-track {
            width: 100%; height: 4px; cursor: pointer; background: #e2e8f0; border-radius: 2px;
        }
    </style>
</head>
<body class="bg-slate-100 min-h-screen p-4 font-sans text-slate-800">

    <div class="max-w-4xl mx-auto flex flex-col gap-6">
        <!-- Card -->
        <div class="bg-slate-50 border border-slate-200 shadow-md rounded-lg overflow-hidden">
            <!-- Header -->
            <div class="bg-white border-b border-slate-100 p-6 pb-4">
                <h1 class="text-xl font-bold text-slate-700 flex items-center gap-2">
                    <i data-lucide="activity" class="w-6 h-6"></i>
                    <span>阻抗控制可视化 (Flask单文件版)</span>
                </h1>
                <p class="text-sm text-slate-500 mt-1">
                    Python 后端计算 (M, B, K) -> 前端 SVG 渲染
                </p>
            </div>

            <!-- Content -->
            <div class="p-6">
                <!-- Sliders Control Panel -->
                <div class="grid grid-cols-1 md:grid-cols-3 gap-8 mb-8 bg-white p-4 rounded-lg border border-slate-100 shadow-sm">
                    <div class="space-y-3">
                        <div class="flex justify-between items-center">
                            <label class="font-bold text-blue-700">质量 (M)</label>
                            <span id="val-m" class="font-mono text-sm bg-slate-100 px-2 py-1 rounded">1.0</span>
                        </div>
                        <input type="range" id="input-m" min="0.1" max="5" step="0.1" value="1">
                        <p class="text-xs text-slate-400">主导高频：影响惯性力</p>
                    </div>

                    <div class="space-y-3">
                        <div class="flex justify-between items-center">
                            <label class="font-bold text-red-700">阻尼 (B)</label>
                            <span id="val-b" class="font-mono text-sm bg-slate-100 px-2 py-1 rounded">1.0</span>
                        </div>
                        <input type="range" id="input-b" min="0" max="10" step="0.1" value="1">
                        <p class="text-xs text-slate-400">主导共振：消耗能量</p>
                    </div>

                    <div class="space-y-3">
                        <div class="flex justify-between items-center">
                            <label class="font-bold text-green-700">刚度 (K)</label>
                            <span id="val-k" class="font-mono text-sm bg-slate-100 px-2 py-1 rounded">5.0</span>
                        </div>
                        <input type="range" id="input-k" min="0" max="20" step="0.5" value="5">
                        <p class="text-xs text-slate-400">主导低频：抵抗位移</p>
                    </div>
                </div>

                <!-- Tabs Navigation -->
                <div class="flex space-x-1 rounded-lg bg-slate-200 p-1 mb-6 w-full">
                    <button id="tab-btn-time" class="w-full rounded-md py-2.5 text-sm font-medium leading-5 bg-white shadow text-blue-700 transition-all" onclick="switchTab('time')">
                        1. 时域动画 & S域极点
                    </button>
                    <button id="tab-btn-freq" class="w-full rounded-md py-2.5 text-sm font-medium leading-5 text-slate-600 hover:bg-white/[0.12] transition-all" onclick="switchTab('freq')">
                        2. 频率响应 (Bode)
                    </button>
                </div>

                <!-- Tab 1: Time & Laplace -->
                <div id="tab-content-time" class="grid grid-cols-1 lg:grid-cols-2 gap-8">
                    <!-- Physics Animation -->
                    <div class="bg-white p-4 rounded-xl border border-slate-200 shadow-sm flex flex-col items-center">
                        <div class="w-full flex justify-between items-center mb-4">
                            <h3 class="font-bold text-slate-700 flex items-center gap-2">
                                <i data-lucide="activity" class="w-4 h-4"></i> 物理时域
                            </h3>
                            <button id="play-btn" class="bg-blue-600 hover:bg-blue-700 text-white rounded-full p-1.5 transition-colors shadow-sm flex items-center justify-center w-8 h-8">
                                <i data-lucide="play" class="w-4 h-4 fill-current"></i>
                            </button>
                        </div>

                        <!-- Mass-Spring Viz -->
                        <div class="relative w-full h-32 bg-slate-50 border-b border-slate-100 mb-4 overflow-hidden rounded">
                            <div class="absolute top-1/2 left-0 w-full h-0.5 bg-slate-200 transform -translate-y-1/2"></div>
                            <div class="absolute top-4 bottom-4 left-4 w-2 bg-slate-300 rounded"></div>
                            <!-- Moving Mass -->
                            <div id="mass-block" class="absolute top-1/2 w-16 h-16 bg-blue-500 rounded-lg shadow-lg flex items-center justify-center text-white font-bold border-b-4 border-blue-700"
                                 style="left: 50px; transform: translateY(-50%); will-change: left;">
                                M
                            </div>
                            <!-- Spring -->
                            <svg class="absolute top-1/2 left-6 h-8 w-full pointer-events-none transform -translate-y-1/2 overflow-visible">
                                <path id="spring-path" d="M 0 0 L 50 0" fill="none" stroke="#22c55e" stroke-width="3"/>
                            </svg>
                        </div>

                        <!-- Trajectory Plot -->
                        <div class="w-full h-48 relative border-l border-b border-slate-300">
                            <svg class="w-full h-full overflow-visible" viewBox="0 0 100 100" preserveAspectRatio="none">
                                <line x1="0" y1="50" x2="100" y2="50" stroke="#e2e8f0" stroke-width="1" />
                                <polyline id="trajectory-line" fill="none" stroke="#3b82f6" stroke-width="2" points=""/>
                                <line id="time-cursor" x1="0" y1="0" x2="0" y2="100" stroke="#ef4444" stroke-dasharray="4" style="display:none;"/>
                            </svg>
                        </div>
                    </div>

                    <!-- S-Plane -->
                    <div class="bg-white p-4 rounded-xl border border-slate-200 shadow-sm flex flex-col items-center">
                        <h3 class="font-bold text-slate-700 mb-4 flex items-center gap-2">
                            <i data-lucide="target" class="w-4 h-4"></i> S域 (S-Plane)
                        </h3>
                        <div class="w-64 h-64 relative bg-slate-50 border border-slate-300 rounded-lg overflow-hidden mb-4">
                            <div class="absolute top-1/2 left-0 w-full h-px bg-slate-400"></div>
                            <div class="absolute top-0 left-1/2 w-px h-full bg-slate-400"></div>
                            <div id="poles-container" class="absolute inset-0 w-full h-full pointer-events-none"></div>
                        </div>
                        <div class="text-xs text-slate-500 w-full px-2 text-center">
                            红色 X 代表极点。X轴=衰减，Y轴=频率
                        </div>
                    </div>
                </div>

                <!-- Tab 2: Frequency Response -->
                <div id="tab-content-freq" class="hidden bg-white p-6 rounded-xl border border-slate-200 shadow-sm">
                    <h3 class="font-bold text-slate-700 mb-2 flex items-center gap-2">动态刚度 (Dynamic Stiffness)</h3>
                    <p class="text-sm text-slate-500 mb-6">Y轴 = 力 |F| (对数), X轴 = 频率 ω (对数)</p>
                    <div class="w-full h-64 relative border-l border-b border-slate-400">
                        <svg class="w-full h-full overflow-visible" preserveAspectRatio="none">
                            <rect x="0" y="0" width="40%" height="100%" fill="#dcfce7" opacity="0.3"></rect>
                            <rect x="60%" y="0" width="40%" height="100%" fill="#dbeafe" opacity="0.3"></rect>
                            <text x="5" y="20" class="text-xs fill-green-700 font-bold">低频 (K主导)</text>
                            <text x="95%" y="20" text-anchor="end" class="text-xs fill-blue-700 font-bold">高频 (M主导)</text>
                            <polyline id="freq-line" fill="none" stroke="#475569" stroke-width="3" points=""/>
                            <g id="freq-dots"></g>
                        </svg>
                    </div>
                </div>
            </div>
        </div>
    </div>

    <script>
        // 初始化 Lucide 图标
        if (typeof lucide !== 'undefined') {
            lucide.createIcons();
        }

        const state = {
            m: 1.0, b: 1.0, k: 5.0,
            trajectory: [],
            poles: [],
            freqResponse: [],
            isPlaying: false,
            startTime: null,
            animationId: null
        };

        const inputs = { m: document.getElementById('input-m'), b: document.getElementById('input-b'), k: document.getElementById('input-k') };
        const displays = { m: document.getElementById('val-m'), b: document.getElementById('val-b'), k: document.getElementById('val-k') };
        const els = {
            massBlock: document.getElementById('mass-block'),
            springPath: document.getElementById('spring-path'),
            trajectoryLine: document.getElementById('trajectory-line'),
            timeCursor: document.getElementById('time-cursor'),
            polesContainer: document.getElementById('poles-container'),
            freqLine: document.getElementById('freq-line'),
            freqDots: document.getElementById('freq-dots'),
            playBtn: document.getElementById('play-btn')
        };

        async function updateData() {
            try {
                const response = await fetch('/api/calculate', {
                    method: 'POST',
                    headers: { 'Content-Type': 'application/json' },
                    body: JSON.stringify({ m: state.m, b: state.b, k: state.k })
                });
                if (!response.ok) throw new Error('Network error');
                const data = await response.json();
                
                state.poles = data.poles;
                state.trajectory = data.trajectory;
                state.freqResponse = data.freq_response;
                
                renderStaticCharts();
                if (!state.isPlaying && state.trajectory.length > 0) {
                     moveMass(state.trajectory[0].x);
                }
            } catch (error) {
                console.error("Error fetching data:", error);
            }
        }

        function renderStaticCharts() {
            els.polesContainer.innerHTML = '';
            // 绘制极点
            state.poles.forEach(p => {
                const x = 50 + (p.re / 5) * 50; 
                const y = 50 - (p.im / 5) * 50; 
                const div = document.createElement('div');
                div.className = "absolute text-red-600 font-bold text-xl leading-none select-none transform -translate-x-1/2 -translate-y-1/2";
                div.style.left = `${Math.max(0, Math.min(100, x))}%`;
                div.style.top = `${Math.max(0, Math.min(100, y))}%`;
                div.innerText = '✖';
                els.polesContainer.appendChild(div);
            });
            
            // 绘制时域曲线
            if(state.trajectory.length) {
                const points = state.trajectory.map(p => `${(p.t/10)*100},${50 - (p.x * 40)}`).join(' ');
                els.trajectoryLine.setAttribute('points', points);
            }

            // 绘制频域响应
            if(state.freqResponse.length) {
                const freqPoints = state.freqResponse.map(pt => {
                    const x = ((Math.log10(pt.f) + 1) / 3) * 100;
                    const logMag = Math.log10(Math.max(1, pt.mag));
                    const y = 100 - (logMag / 4) * 100; 
                    return `${x}%,${Math.max(0, Math.min(100, y))}%`;
                }).join(' ');
                els.freqLine.setAttribute('points', freqPoints);
            }
        }

        function moveMass(xVal) {
            const baseLeft = 50;
            const scale = 150;
            const currentLeft = baseLeft + xVal * scale;
            
            // 重要：由于内联了 .absolute 样式，这里一定生效
            els.massBlock.style.left = `${currentLeft}px`;
            
            const endX = currentLeft - 5; 
            const mid = endX / 2;
            const d = `M 0 0 Q ${mid/2} -10 ${mid} 0 T ${endX} 0`;
            els.springPath.setAttribute('d', d);
        }

        function animate(timestamp) {
            if (!state.startTime) state.startTime = timestamp;
            const progress = (timestamp - state.startTime) / 1000;

            if (progress > 10 || !state.isPlaying) {
                stopAnimation();
                return;
            }

            const idx = Math.min(Math.floor(progress / 0.05), state.trajectory.length - 1);
            const point = state.trajectory[idx];
            
            if (point) {
                moveMass(point.x);
                els.timeCursor.setAttribute('x1', (point.t/10)*100);
                els.timeCursor.setAttribute('x2', (point.t/10)*100);
            }

            state.animationId = requestAnimationFrame(animate);
        }

        function startAnimation() {
            if (state.isPlaying) return;
            state.isPlaying = true;
            state.startTime = null;
            els.timeCursor.style.display = 'block';
            els.playBtn.innerHTML = '<i data-lucide="rotate-ccw" class="w-4 h-4 fill-current"></i>';
            if(typeof lucide !== 'undefined') lucide.createIcons();
            state.animationId = requestAnimationFrame(animate);
        }

        function stopAnimation() {
            state.isPlaying = false;
            if(state.animationId) cancelAnimationFrame(state.animationId);
            els.timeCursor.style.display = 'none';
            els.playBtn.innerHTML = '<i data-lucide="play" class="w-4 h-4 fill-current"></i>';
            if(typeof lucide !== 'undefined') lucide.createIcons();
            if(state.trajectory.length > 0) moveMass(state.trajectory[0].x);
        }

        ['m', 'b', 'k'].forEach(key => {
            inputs[key].addEventListener('input', (e) => {
                const val = parseFloat(e.target.value);
                state[key] = val;
                displays[key].innerText = val.toFixed(1);
                updateData();
            });
        });

        els.playBtn.addEventListener('click', () => {
            if (state.isPlaying) stopAnimation();
            else startAnimation();
        });
        
        window.switchTab = function(tab) {
            const tContent = document.getElementById('tab-content-time');
            const fContent = document.getElementById('tab-content-freq');
            const tBtn = document.getElementById('tab-btn-time');
            const fBtn = document.getElementById('tab-btn-freq');

            if (tab === 'time') {
                tContent.classList.remove('hidden');
                fContent.classList.add('hidden');
                tBtn.classList.add('bg-white', 'shadow', 'text-blue-700');
                tBtn.classList.remove('text-slate-600');
                fBtn.classList.remove('bg-white', 'shadow', 'text-blue-700');
            } else {
                tContent.classList.add('hidden');
                fContent.classList.remove('hidden');
                fBtn.classList.add('bg-white', 'shadow', 'text-blue-700');
                fBtn.classList.remove('text-slate-600');
                tBtn.classList.remove('bg-white', 'shadow', 'text-blue-700');
            }
        }

        updateData();
    </script>
</body>
</html>
"""

def calculate_physics(m, b, k):
    """
    在后端执行所有的物理学计算 (保持原有逻辑)
    """
    discriminant = b**2 - 4*m*k
    poles = []
    
    if discriminant >= 0:
        r1 = (-b + math.sqrt(discriminant)) / (2 * m)
        r2 = (-b - math.sqrt(discriminant)) / (2 * m)
        poles = [{'re': r1, 'im': 0}, {'re': r2, 'im': 0}]
    else:
        real_part = -b / (2 * m)
        imag_part = math.sqrt(abs(discriminant)) / (2 * m)
        poles = [{'re': real_part, 'im': imag_part}, {'re': real_part, 'im': -imag_part}]

    trajectory = []
    dt = 0.05
    duration = 10
    steps = int(duration / dt)
    
    for i in range(steps + 1):
        t = i * dt
        x_val = 0
        
        if discriminant > 0:
            r1 = poles[0]['re']
            r2 = poles[1]['re']
            if abs(r1 - r2) < 1e-9:
                 x_val = math.exp(r1 * t) * (1 - r1 * t)
            else:
                 x_val = (r2 * math.exp(r1 * t) - r1 * math.exp(r2 * t)) / (r2 - r1)
        elif discriminant == 0:
            r = -b / (2 * m)
            x_val = math.exp(r * t) * (1 - r * t)
        else:
            alpha = -poles[0]['re']
            omega = poles[0]['im']
            if omega == 0: 
                x_val = math.exp(-alpha * t)
            else:
                x_val = math.exp(-alpha * t) * (math.cos(omega * t) + (alpha / omega) * math.sin(omega * t))
        
        trajectory.append({'t': t, 'x': x_val})

    freq_response = []
    for i in range(101):
        omega = 0.1 * (10 ** (i * 3 / 100))
        real = k - m * omega * omega
        imag = b * omega
        magnitude = math.sqrt(real**2 + imag**2)
        
        term_k = k
        term_m = m * omega * omega
        term_b = b * omega
        
        dominance = 'mixed'
        if term_k > 2 * term_m and term_k > 2 * term_b:
            dominance = 'stiffness'
        elif term_m > 2 * term_k and term_m > 2 * term_b:
            dominance = 'mass'
            
        freq_response.append({'f': omega, 'mag': magnitude, 'dom': dominance})

    return {'poles': poles, 'trajectory': trajectory, 'freq_response': freq_response}

@app.route('/')
def index():
    # 直接渲染内置的 HTML 字符串，无需 templates 文件夹
    return render_template_string(HTML_TEMPLATE)

@app.route('/api/calculate', methods=['POST'])
def get_data():
    data = request.json
    try:
        m = float(data.get('m', 1))
        b = float(data.get('b', 1))
        k = float(data.get('k', 5))
        m = max(0.1, m)
        b = max(0, b)
        k = max(0, k)
        
        result = calculate_physics(m, b, k)
        return jsonify(result)
    except Exception as e:
        return jsonify({'error': str(e)}), 400

if __name__ == '__main__':
    app.run(debug=True, port=5000)