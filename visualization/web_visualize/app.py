"""
阻抗控制可视化 Flask 应用
展示 M-B-K 系统的时域响应、S平面极点和频率响应
"""

from flask import Flask, render_template, request, jsonify
import math

app = Flask(__name__)


def calculate_physics(m, b, k):
    """
    计算阻抗系统的物理特性

    参数:
        m (float): 质量
        b (float): 阻尼系数
        k (float): 刚度系数

    返回:
        dict: 包含极点、时域轨迹和频率响应的字典
    """
    # 计算极点 (二阶系统的特征方程: ms^2 + bs + k = 0)
    discriminant = b**2 - 4*m*k
    poles = []

    if discriminant >= 0:
        # 实数极点
        r1 = (-b + math.sqrt(discriminant)) / (2 * m)
        r2 = (-b - math.sqrt(discriminant)) / (2 * m)
        poles = [{'re': r1, 'im': 0}, {'re': r2, 'im': 0}]
    else:
        # 复数极点 (共轭对)
        real_part = -b / (2 * m)
        imag_part = math.sqrt(abs(discriminant)) / (2 * m)
        poles = [
            {'re': real_part, 'im': imag_part},
            {'re': real_part, 'im': -imag_part}
        ]

    # 计算时域响应 (阶跃响应)
    trajectory = []
    dt = 0.05
    duration = 10
    steps = int(duration / dt)

    for i in range(steps + 1):
        t = i * dt
        x_val = 0

        if discriminant > 0:
            # 过阻尼情况
            r1 = poles[0]['re']
            r2 = poles[1]['re']
            if abs(r1 - r2) < 1e-9:
                x_val = math.exp(r1 * t) * (1 - r1 * t)
            else:
                x_val = (r2 * math.exp(r1 * t) - r1 * math.exp(r2 * t)) / (r2 - r1)
        elif discriminant == 0:
            # 临界阻尼
            r = -b / (2 * m)
            x_val = math.exp(r * t) * (1 - r * t)
        else:
            # 欠阻尼 (振荡)
            alpha = -poles[0]['re']
            omega = poles[0]['im']
            if omega == 0:
                x_val = math.exp(-alpha * t)
            else:
                x_val = math.exp(-alpha * t) * (
                    math.cos(omega * t) + (alpha / omega) * math.sin(omega * t)
                )

        trajectory.append({'t': t, 'x': x_val})

    # 计算频率响应 (动态刚度)
    freq_response = []
    for i in range(101):
        omega = 0.1 * (10 ** (i * 3 / 100))  # 对数频率扫描 0.1 到 100 rad/s

        # 阻抗 Z(jω) = K + jωB - ω²M
        real = k - m * omega * omega
        imag = b * omega
        magnitude = math.sqrt(real**2 + imag**2)

        # 判断哪个项占主导
        term_k = k
        term_m = m * omega * omega
        term_b = b * omega

        dominance = 'mixed'
        if term_k > 2 * term_m and term_k > 2 * term_b:
            dominance = 'stiffness'
        elif term_m > 2 * term_k and term_m > 2 * term_b:
            dominance = 'mass'

        freq_response.append({
            'f': omega,
            'mag': magnitude,
            'dom': dominance
        })

    return {
        'poles': poles,
        'trajectory': trajectory,
        'freq_response': freq_response
    }


@app.route('/')
def index():
    """主页路由"""
    return render_template('index.html')


@app.route('/api/calculate', methods=['POST'])
def calculate():
    """API 端点：计算物理参数"""
    data = request.json

    try:
        # 获取并验证参数
        m = float(data.get('m', 1.0))
        b = float(data.get('b', 1.0))
        k = float(data.get('k', 5.0))

        # 确保参数在合理范围内
        m = max(0.1, m)
        b = max(0, b)
        k = max(0, k)

        result = calculate_physics(m, b, k)
        return jsonify(result)

    except Exception as e:
        return jsonify({'error': str(e)}), 400


if __name__ == '__main__':
    print("🚀 启动阻抗控制可视化服务器...")
    print("📍 访问 http://localhost:5000")
    app.run(debug=True, host='0.0.0.0', port=5000)
