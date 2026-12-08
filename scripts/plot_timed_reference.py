"""Illustrate the tracking-reference correction; this is not a dynamics result."""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    out = Path('artifacts/cad_timed_reserve_v2/figures')
    out.mkdir(parents=True, exist_ok=True)
    t = np.linspace(0, .02, 101)
    ramp = 5*t
    endpoint = np.full_like(t, .1)
    fig, axes = plt.subplots(1, 2, figsize=(12, 4), layout='constrained')
    axes[0].plot(t*1000, np.rad2deg(endpoint), '--', label='Commanded endpoint')
    axes[0].plot(t*1000, np.rad2deg(ramp), label='Timed reference = ideal actual position')
    axes[0].set(ylabel='Position change (degrees)', xlabel='Time since command (ms)', title='20 ms command at 5 rad/s')
    axes[1].plot(t*1000, np.rad2deg(endpoint-ramp), '--', label='Error to future endpoint')
    axes[1].plot(t*1000, np.zeros_like(t), label='Time-aligned tracking error')
    axes[1].set(ylabel='Error (degrees)', xlabel='Time since command (ms)', title='Perfect tracking should have zero tracking error')
    for ax in axes:
        ax.legend(fontsize=8); ax.grid(alpha=.2)
    fig.suptitle('Kinematic explanation only: torque, acceleration and loaded tracking still need validation')
    fig.savefig(out/'tracking_reference_explanation.png', dpi=160)
    plt.close(fig)


if __name__ == '__main__':
    main()
