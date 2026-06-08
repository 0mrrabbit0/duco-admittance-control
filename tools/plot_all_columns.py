import csv
import matplotlib.pyplot as plt
import math
import os

# 文件路径
csv_path = 'DucoAdmittanceControl/examples/drag_teach_debug.csv'
output_plot = 'all_columns_curve.png'

def main():
    if not os.path.exists(csv_path):
        print(f"错误: 找不到文件 {csv_path}")
        return

    data = {}
    time_col = None
    headers = []

    # 读取数据
    with open(csv_path, 'r') as csvfile:
        reader = csv.DictReader(csvfile)
        # 清理表头空格
        reader.fieldnames = [name.strip() for name in reader.fieldnames]
        headers = reader.fieldnames
        
        # 初始化数据存储
        for h in headers:
            data[h] = []
            
        # 确定时间列 (通常是 'time' 或第一列)
        if 'time' in headers:
            time_col = 'time'
        else:
            time_col = headers[0]

        for row in reader:
            try:
                for h in headers:
                    val = float(row[h])
                    data[h].append(val)
            except ValueError:
                continue

    # 准备绘图
    # 除去时间列的其他列都需要绘制
    plot_cols = [h for h in headers if h != time_col]
    num_plots = len(plot_cols)
    
    # 计算子图布局 (例如 3列 x N行)
    cols_per_row = 3
    rows = math.ceil(num_plots / cols_per_row)
    
    fig, axes = plt.subplots(rows, cols_per_row, figsize=(15, 3 * rows), sharex=True)
    fig.suptitle(f'All Columns vs {time_col}', fontsize=16)
    
    # 展平 axes 数组以便遍历，处理只有1行的情况
    if rows == 1:
        axes = axes.reshape(1, -1)
    else:
        axes = axes.flatten()

    for i, col_name in enumerate(plot_cols):
        ax = axes[i]
        ax.plot(data[time_col], data[col_name], label=col_name)
        ax.set_title(col_name)
        ax.grid(True, linestyle='--', alpha=0.6)
        ax.legend(loc='upper right', fontsize='small')
        
        # 只在最后一行显示 x 轴标签
        if i >= num_plots - cols_per_row:
            ax.set_xlabel(time_col)

    # 隐藏多余的空子图
    for j in range(i + 1, len(axes)):
        fig.delaxes(axes[j])

    plt.tight_layout(rect=[0, 0.03, 1, 0.97]) # 留出标题空间
    plt.savefig(output_plot)
    print(f"成功绘制所有列数据并保存至: {output_plot}")

if __name__ == "__main__":
    main()
