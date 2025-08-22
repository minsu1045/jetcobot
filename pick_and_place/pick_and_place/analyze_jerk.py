#!/usr/bin/env python3
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

def compute_rms_jerk(csv_file):
    df = pd.read_csv(csv_file)
    time = df["time"].values
    rms_values = []

    for j in range(1, 7):  # J1 ~ J6
        pos = df[f"j{j}"].values
        dt = np.mean(np.diff(time))

        vel = np.gradient(pos, dt)
        acc = np.gradient(vel, dt)
        jerk = np.gradient(acc, dt)

        rms = np.sqrt(np.mean(jerk**2))
        rms_values.append(rms)
    return rms_values

def main(before_csv, after_csv):
    rms_before = compute_rms_jerk(before_csv)
    rms_after = compute_rms_jerk(after_csv)

    print("-------------------------------------------------")
    print(f"{'Joint':<6} {'RMS jerk (Before)':<20} {'RMS jerk (After)':<20} {'개선율(%)'}")
    print("-------------------------------------------------")

    improvements = []
    for j in range(6):
        improvement = (1 - rms_after[j]/rms_before[j]) * 100
        improvements.append(improvement)
        print(f"J{j+1:<5} {rms_before[j]:<20.2f} {rms_after[j]:<20.2f} {improvement:.1f}")

    # 📊 그래프 1: Before vs After RMS jerk
    labels = [f"J{i+1}" for i in range(6)]
    x = np.arange(len(labels))
    width = 0.35

    fig, ax = plt.subplots()
    ax.bar(x - width/2, rms_before, width, label="Before")
    ax.bar(x + width/2, rms_after, width, label="After")

    ax.set_ylabel("RMS jerk")
    ax.set_title("Before vs After RMS jerk per Joint")
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.legend()

    # 📊 그래프 2: 개선율(%)
    fig2, ax2 = plt.subplots()
    ax2.bar(labels, improvements, color="green")
    ax2.set_ylabel("Improvement (%)")
    ax2.set_title("RMS jerk Improvement per Joint")

    fig.savefig("rms_jerk_before_after.png")
    fig2.savefig("rms_jerk_improvement.png")
    print("✅ 그래프 저장 완료: rms_jerk_before_after.png, rms_jerk_improvement.png")

if __name__ == "__main__":
    # 👉 CSV 파일명 수정해서 실행하세요
    main("joint_log_before.csv", "joint_log_after.csv")
