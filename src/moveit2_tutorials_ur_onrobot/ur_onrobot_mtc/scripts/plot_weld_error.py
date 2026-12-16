#!/usr/bin/env python3
"""Plot only measured, complete weld datasets; never fabricate missing samples."""
import argparse
import csv
from pathlib import Path


def plot_file(path):
    summary_path = path.with_name(path.stem + '_summary.csv')
    if not summary_path.is_file():
        print(f'SKIP {path.name}: missing summary')
        return False
    with summary_path.open(newline='') as handle:
        summary = next(csv.DictReader(handle))
    if summary['data_valid'] != '1' or summary['execution_success'] != '1':
        print(f'SKIP {path.name}: incomplete execution or insufficient feedback')
        return False
    with path.open(newline='') as handle:
        rows = list(csv.DictReader(handle))
    if len(rows) < 2:
        print(f'SKIP {path.name}: fewer than two samples')
        return False
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    time = [float(row['weld_elapsed_s']) for row in rows]
    geometric = [float(row['geometric_error_mm']) for row in rows]
    tracking = [float(row['tracking_error_mm']) for row in rows]
    figure, axes = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    axes[0].plot(time, geometric, color='#004B80', linewidth=1.5)
    axes[0].set_ylabel('Distance to seam (mm)')
    axes[0].set_title(f"Component {summary['component']}, pad {summary['pad']} ({summary['reference']})")
    axes[1].plot(time, tracking, color='#C27620', linewidth=1.5)
    axes[1].set_ylabel('Actual vs desired tip (mm)')
    axes[1].set_xlabel('Time from weld start (s)')
    for ax in axes:
        ax.grid(True, alpha=0.3)
    figure.tight_layout()
    output = path.with_suffix('.png')
    figure.savefig(output, dpi=180)
    plt.close(figure)
    print(f"{output}: RMSE={summary['rmse_mm']} mm, MAX={summary['max_error_mm']} mm, N={len(rows)}")
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv', nargs='?', type=Path)
    parser.add_argument('--directory', type=Path)
    args = parser.parse_args()
    if bool(args.csv) == bool(args.directory):
        parser.error('Choose one CSV or --directory')
    files = sorted(args.directory.glob('weld_*.csv')) if args.directory else [args.csv]
    files = [p for p in files if not p.stem.endswith('_summary')]
    plotted = sum(plot_file(p) for p in files)
    if not plotted:
        raise SystemExit('No complete, valid weld measurements available to plot.')


if __name__ == '__main__':
    main()
