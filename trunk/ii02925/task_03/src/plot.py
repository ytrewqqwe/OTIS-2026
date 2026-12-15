import csv
import os
import sys
import matplotlib.pyplot as plt


def plot_pid_results(
    csv_path="pid_results.csv",
    output_png="pid_plot.png",
    title="PID Control Transient Response",
):
    if not os.path.exists(csv_path):
        print(f"Error: file '{csv_path}' not found. Run the C++ program first.")
        return

    steps = []
    setpoints = []
    y_values = []
    errors = []
    controls = []

    with open(csv_path, mode="r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            steps.append(int(row["step"]))
            setpoints.append(float(row["setpoint"]))
            y_values.append(float(row["y_after"]))
            errors.append(float(row["error"]))
            controls.append(float(row["control_u"]))

    if not steps:
        print("Error: CSV file contains no data rows.")
        return

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 6.5), sharex=True)

    ax1.plot(steps, setpoints, label="Setpoint w(τ)", linestyle="--", color="black", linewidth=1.5)
    ax1.plot(steps, y_values, label="Plant Output y(τ)", color="tab:blue", linewidth=2.0)
    ax1.set_title(title)
    ax1.set_ylabel("Temperature y(τ)")
    ax1.grid(True, linestyle=":", alpha=0.7)
    ax1.legend(loc="best")

    ax2.plot(steps, controls, label="Control Signal u(τ)", color="tab:red", linewidth=1.8)
    ax2.plot(steps, errors, label="Error e(τ)", linestyle="--", color="tab:green", linewidth=1.3)
    ax2.set_xlabel("Discrete Step (τ)")
    ax2.set_ylabel("u(τ) / e(τ)")
    ax2.grid(True, linestyle=":", alpha=0.7)
    ax2.legend(loc="best")

    plt.tight_layout()
    plt.savefig(output_png, dpi=150)
    print(f"Plot saved to {output_png}")
    plt.show()


if __name__ == "__main__":
    csv_arg = sys.argv[1] if len(sys.argv) > 1 else "pid_results.csv"
    png_arg = sys.argv[2] if len(sys.argv) > 2 else "pid_plot.png"
    title_arg = sys.argv[3] if len(sys.argv) > 3 else "PID Control Transient Response"
    plot_pid_results(csv_arg, png_arg, title_arg)