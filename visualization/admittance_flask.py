from flask import Flask, render_template, request, jsonify
import math

app = Flask(__name__)

def calculate_physics(m, b, k):
    """
    在后端执行所有的物理学计算
    """
    # 1. 计算极点 (Poles)
    # Roots of Ms^2 + Bs + K = 0
    discriminant = b**2 - 4*m*k
    poles = []
    
    if discriminant >= 0:
        # 过阻尼或临界阻尼 (实根)
        r1 = (-b + math.sqrt(discriminant)) / (2 * m)
        r2 = (-b - math.sqrt(discriminant)) / (2 * m)
        poles = [{'re': r1, 'im': 0}, {'re': r2, 'im': 0}]
    else:
        # 欠阻尼 (复数根)
        real_part = -b / (2 * m)
        imag_part = math.sqrt(abs(discriminant)) / (2 * m)
        poles = [
            {'re': real_part, 'im': imag_part},
            {'re': real_part, 'im': -imag_part}
        ]

    # 2. 计算时域轨迹 (Time Domain Trajectory)
    # 模拟 10秒内的步阶响应/初始条件响应
    trajectory = []
    dt = 0.05
    duration = 10
    steps = int(duration / dt)
    
    for i in range(steps + 1):
        t = i * dt
        x_val = 0
        
        if discriminant > 0:
            # 过阻尼
            r1 = poles[0]['re']
            r2 = poles[1]['re']
            if abs(r1 - r2) < 1e-9: # 避免除以零
                 x_val = math.exp(r1 * t) * (1 - r1 * t)
            else:
                 x_val = (r2 * math.exp(r1 * t) - r1 * math.exp(r2 * t)) / (r2 - r1)
        elif discriminant == 0:
            # 临界阻尼
            r = -b / (2 * m)
            x_val = math.exp(r * t) * (1 - r * t)
        else:
            # 欠阻尼
            alpha = -poles[0]['re']
            omega = poles[0]['im']
            # x(t) = e^(-alpha*t) * (cos(omega*t) + (alpha/omega)*sin(omega*t))
            if omega == 0: 
                x_val = math.exp(-alpha * t)
            else:
                x_val = math.exp(-alpha * t) * (math.cos(omega * t) + (alpha / omega) * math.sin(omega * t))
        
        trajectory.append({'t': t, 'x': x_val})

    # 3. 计算频率响应 (Frequency Response)
    # Dynamic Stiffness |F/X| vs Frequency
    freq_response = []
    # Log scale approximation: 0.1 to 100 rad/s
    for i in range(101):
        omega = 0.1 * (10 ** (i * 3 / 100)) # Log sweep
        
        # |Z(jw)| = |K - Mw^2 + jBw|
        real = k - m * omega * omega
        imag = b * omega
        magnitude = math.sqrt(real**2 + imag**2)
        
        # Determine dominance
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
    return render_template('index.html')

@app.route('/api/calculate', methods=['POST'])
def get_data():
    data = request.json
    try:
        m = float(data.get('m', 1))
        b = float(data.get('b', 1))
        k = float(data.get('k', 5))
        # 简单的参数限制，防止崩溃
        m = max(0.1, m)
        b = max(0, b)
        k = max(0, k)
        
        result = calculate_physics(m, b, k)
        return jsonify(result)
    except Exception as e:
        return jsonify({'error': str(e)}), 400

if __name__ == '__main__':
    app.run(debug=True, port=5000)