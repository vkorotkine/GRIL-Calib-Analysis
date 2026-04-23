#!/usr/bin/env python3
from pathlib import Path
import pygril.dataset
import pygril.orchestration as py_orchestration
from estimation_evaluation_toolbox.analysis import Analysis
from pygril.orchestration import GrilOrchestrator
import functools
from estimation_evaluation_toolbox.utils.pandas_utils import (
    format_pd_frame_vectors,
    pandas_print_context,
)
from estimation_evaluation_toolbox.override_config import OverrideConfig
import itertools
import numpy as np
import argparse
import matplotlib
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches


# Absolute APE thresholds per dataset, keyed by dataset_id.
# Gazebo datasets have tight thresholds (known ground truth).
# Real datasets use looser thresholds.
THRESHOLDS = {
    "gazebo_velo": {
        "ape_rot_odom (deg)": 10.0,
        "ape_pos_odom (m)": 5.0,
        "ape_rot_lio (deg)": 10.0,
        "ape_pos_lio (m)": 5.0,
    },
    "gate_01": {
        "ape_rot_odom (deg)": 10.0,
        "ape_pos_odom (m)": 5.0,
        "ape_rot_lio (deg)": 10.0,
        "ape_pos_lio (m)": 5.0,
    },
    "hall_04": {
        "ape_rot_odom (deg)": 360,  # No attitude provided for ground truth, set to identity.
        "ape_pos_odom (m)": 5.0,
        "ape_rot_lio (deg)": 360,
        "ape_pos_lio (m)": 5.0,
    },
}

# Real datasets where LIO with estimated calibration must improve over pure LiDAR odometry.
IMPROVEMENT_DATASETS = ["gate_01"]


def test_gril_calib(dataset_ids):
    test_dataset_ids = dataset_ids

    all_datasets = pygril.dataset.datasets_gril(
        dataset_dirs={
            "gazebo": Path("/home/datasets/gazebo"),
            "m2dgr": Path("/home/datasets/M2DGR"),
        }
    )

    full_ds_list = []
    for _, ds_dict in all_datasets.items():
        for ds_id, ds in ds_dict.items():
            full_ds_list.append(ds)

    ds_list = [ds for ds in full_ds_list if ds.dataset_id() in test_dataset_ids]

    overriders = [
        # OverrideConfig(["odometry_method"], "odom method", "loam"),
        OverrideConfig(
            [
                (["common", "odometry_method"], "odometry_method", pipeline),
                (["preprocess", "min_range"], "min_range", min_range),
            ]
        )
        # for min_range, pipeline in itertools.product([0.25, 1], ["loam", "kiss"])
        # for min_range, pipeline in itertools.product([0], ["loam", "kiss"])
        for min_range, pipeline in itertools.product([0], ["loam"])
        # for min_range, pipeline in itertools.product([0], ["loam"])
    ]

    factories = get_factories()
    analysis = Analysis(
        analysis_id="test_analysis_calibration",
        orchestrator_factories=factories,
        dataset_list=ds_list,
        output_dir=Path(
            "/home/catkin_ws/src/gril-calib/python/tests/integration_test_output"
        ),
        overriders=overriders,
        rerun_alg=[True, False, False],
        rerun_metrics=[True, True, True],
        rerun_plots=[True, True, True],
        # rerun_alg=[False, False, True] * 3,
        # rerun_metrics=[False, False, True],
        # rerun_plots=[False, False, True],
    )
    df = analysis.execute()

    if "est q_bl" in df:
        df["dr (cm)"] = (df["true r_b_lb (m)"] - df["est r_b_lb (m)"]) * 100
    df_display = format_pd_frame_vectors(df)

    print("Columns:")
    print(df_display.columns)
    cols_ape = [
        "topic",
        "dataset",
        "ape_rot_odom (deg)",
        "ape_pos_odom (m)",
        "ape_rot_lio (deg)",
        "ape_pos_lio (m)",
        "ape_rot_lio_true (deg)",
        "ape_pos_lio_true (m)",
        "odometry_method",
        # "min_range",
    ]
    with pandas_print_context():
        print(df_display[cols_ape])

    # Index(['run_id', 'topic', 'dataset', 'est q_bl', 'est euler (rpy, deg)',
    #        'est r_b_lb (m)', 'tau_lb', 'true q_bl', 'true euler (rpy, deg)',
    #        'true r_b_lb (m)', 'dxi (lie) (deg)', 'ape_rot_odom (deg)',
    #        'ape_pos_odom (m)', 'ape_rot_lio (deg)', 'ape_pos_lio (m)',
    #        'ape_rot_lio_true (deg)', 'ape_pos_lio_true (m)', 'odometry_method',
    #        'min_range', 'dr (cm)'],
    cols_calib_error = [
        "topic",
        "dataset",
        "odometry_method",
        "true euler (rpy, deg)",
        "est euler (rpy, deg)",
        "true r_b_lb (m)",
        "est r_b_lb (m)",
        "dxi (lie) (deg)",
    ]

    with pandas_print_context():
        print(df_display[cols_calib_error].to_string())
        # print(df_display.to_string())

    print_latex_tables(
        df_display,
        cols_ape,
        cols_calib_error,
        analysis.output_dir / "plots" / "tables.tex",
    )
    plot_ape_comparison(
        df_display, analysis.output_dir / "plots" / "ape_comparison.pdf"
    )
    plot_calib_params(df, analysis.output_dir / "plots")

    for dataset_id, thresh in THRESHOLDS.items():
        rows = df[df["dataset"] == dataset_id]
        for _, row in rows.iterrows():
            for metric, limit in thresh.items():
                val = row[metric]
                if val != -1:
                    assert (
                        val < limit
                    ), f"{dataset_id} ({row['run_id']}): {metric}={val:.3f} >= {limit}"

    print("\033[92m====CALIBRATION TEST PASSED====\033[0m")
    print(f"Datasets: {test_dataset_ids}")


def _df_to_latex(df, float_fmt="{:.3g}".format) -> str:
    # A little bit annoying sicne we have bagpy which requries jinja 3.0.3... but pandas formatter needs 3.1.5.S
    # So we need this manual thing.
    def escape(v):
        return str(v).replace("_", r"\_").replace("%", r"\%").replace("&", r"\&")

    def fmt(v):
        if isinstance(v, float):
            return float_fmt(v)
        return escape(v)

    cols = list(df.columns)
    col_spec = "l" * len(cols)
    header = " & ".join(escape(c) for c in cols) + r" \\"
    rows = [" & ".join(fmt(row[c]) for c in cols) + r" \\" for _, row in df.iterrows()]

    lines = [
        rf"\begin{{tabular}}{{{col_spec}}}",
        r"\toprule",
        header,
        r"\midrule",
        *rows,
        r"\bottomrule",
        r"\end{tabular}",
    ]
    return "\n".join(lines) + "\n"


def print_latex_tables(df_display, cols_ape, cols_calib_error, out_path: Path):
    latex_ape = _df_to_latex(df_display[cols_ape])
    latex_calib = _df_to_latex(df_display[cols_calib_error])

    print("\n% === LaTeX: APE Table ===")
    print(latex_ape)
    print("\n% === LaTeX: Calibration Error Table ===")
    print(latex_calib)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w") as f:
        f.write("% === APE Table ===\n")
        f.write(latex_ape)
        f.write("\n% === Calibration Error Table ===\n")
        f.write(latex_calib)
    print(f"\nSaved LaTeX tables to {out_path}")


def plot_ape_comparison(
    df_display,
    out_path=Path(
        "/home/catkin_ws/src/gril-calib/python/tests/integration_test_output/ape_comparison.pdf"
    ),
):
    ape_metrics = [
        ("ape_pos_odom (m)", "APE odom"),
        ("ape_pos_lio (m)", "APE LIO"),
        ("ape_pos_lio_true (m)", "APE LIO true"),
    ]
    colors = ["#1f77b4", "#2ca02c", "#d62728"]  # blue, green, red
    methods = ["loam", "kiss"]
    alphas = {"loam": 1.0, "kiss": 0.45}

    datasets = df_display["dataset"].unique()
    n_datasets = len(datasets)
    n_metrics = len(ape_metrics)
    n_methods = len(methods)
    bars_per_group = n_metrics * n_methods  # 6 bars per dataset
    group_width = bars_per_group + 1.5  # gap between dataset groups
    bar_width = 0.8

    _, ax = plt.subplots(figsize=(max(10, n_datasets * 2.5), 5))

    for ds_idx, dataset in enumerate(datasets):
        group_start = ds_idx * group_width
        df_ds = df_display[df_display["dataset"] == dataset]

        for m_idx, (col, _) in enumerate(ape_metrics):
            for meth_idx, method in enumerate(methods):
                row = df_ds[df_ds["odometry_method"] == method]
                if row.empty or col not in row.columns:
                    continue
                val = row[col].values[0]
                if not isinstance(val, (int, float, np.floating, np.integer)):
                    continue

                bar_pos = group_start + m_idx * n_methods + meth_idx
                ax.bar(
                    bar_pos,
                    val,
                    width=bar_width,
                    color=colors[m_idx],
                    alpha=alphas[method],
                    edgecolor="black",
                    linewidth=0.5,
                )

        # dataset label centered under its group
        group_center = group_start + (bars_per_group - 1) / 2
        ax.text(
            group_center,
            -0.02,
            dataset,
            ha="center",
            va="top",
            fontsize=11,
            rotation=20,
            transform=ax.get_xaxis_transform(),
        )

    ax.set_xticks([])
    ax.set_ylabel("APE position (m)", fontsize=13)
    ax.set_title(
        "APE comparison. Odometry with different calibration, LOAM vs KISS odometry.",
        fontsize=14,
    )
    ax.tick_params(axis="y", labelsize=11)

    # Legend: color = metric, alpha = method
    legend_handles = []
    for (col, label), color in zip(ape_metrics, colors):
        legend_handles.append(
            mpatches.Patch(color=color, alpha=1.0, label=f"{label} (LOAM)")
        )
        legend_handles.append(
            mpatches.Patch(color=color, alpha=alphas["kiss"], label=f"{label} (KISS)")
        )
    ax.legend(handles=legend_handles, loc="upper right", fontsize=11, ncol=2)

    plt.tight_layout()

    out_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(out_path, bbox_inches="tight")
    print(f"\nSaved APE comparison plot to {out_path}")
    # plt.show()


def plot_calib_params(df, out_dir: Path):
    """Two figures (LOAM, KISS). Each has two subplots: euler angles and position.
    Groups by parameter component; bars colored by dataset; true value as diamond marker.
    """
    euler_col_est = "est euler (rpy, deg)"
    euler_col_true = "true euler (rpy, deg)"
    pos_col_est = "est r_b_lb (m)"
    pos_col_true = "true r_b_lb (m)"

    required = [euler_col_est, euler_col_true, pos_col_est, pos_col_true]
    if not all(c in df.columns for c in required):
        print("plot_calib_params: missing calibration columns, skipping.")
        return

    datasets = df["dataset"].unique()
    n_datasets = len(datasets)
    cmap = plt.get_cmap("tab10")
    ds_colors = {ds: cmap(i % 10) for i, ds in enumerate(datasets)}

    euler_labels = ["Roll (deg)", "Pitch (deg)", "Yaw (deg)"]
    pos_labels = ["x (m)", "y (m)", "z (m)"]

    bar_width = 0.7
    group_gap = 1.5  # extra space between parameter groups

    out_dir.mkdir(parents=True, exist_ok=True)

    for method in ["loam", "kiss"]:
        df_m = df[df["odometry_method"] == method]

        fig, (ax_euler, ax_pos) = plt.subplots(
            2, 1, figsize=(max(8, n_datasets * 1.5), 9)
        )
        fig.suptitle(
            f"Calibration parameters — {method.upper()}", fontsize=15, fontweight="bold"
        )

        for ax, param_labels, col_est, col_true, ylabel in [
            (
                ax_euler,
                euler_labels,
                euler_col_est,
                euler_col_true,
                "Euler angle (deg)",
            ),
            (ax_pos, pos_labels, pos_col_est, pos_col_true, "Position (m)"),
        ]:
            group_width = n_datasets + group_gap
            param_centers = []

            for p_idx in range(len(param_labels)):
                group_start = p_idx * group_width

                for ds_idx, dataset in enumerate(datasets):
                    row = df_m[df_m["dataset"] == dataset]
                    if row.empty:
                        continue

                    est_vec = row[col_est].values[0]
                    true_vec = row[col_true].values[0]
                    if est_vec is None or not hasattr(est_vec, "__len__"):
                        continue

                    est_val = float(est_vec[p_idx])
                    true_val = float(true_vec[p_idx])
                    color = ds_colors[dataset]
                    x = group_start + ds_idx

                    ax.bar(
                        x,
                        est_val,
                        width=bar_width,
                        color=color,
                        edgecolor="black",
                        linewidth=0.5,
                    )
                    ax.plot(
                        x,
                        true_val,
                        marker="D",
                        color=color,
                        markeredgecolor="black",
                        markeredgewidth=0.8,
                        markersize=7,
                        zorder=5,
                    )

                param_centers.append(group_start + (n_datasets - 1) / 2)

            ax.set_xticks(param_centers)
            ax.set_xticklabels(param_labels, fontsize=12)
            ax.set_ylabel(ylabel, fontsize=13)
            ax.tick_params(axis="y", labelsize=11)
            ax.axhline(0, color="black", linewidth=0.6, linestyle="--")

        # Shared legend: dataset colors + true-value marker
        legend_handles = [
            mpatches.Patch(color=ds_colors[ds], label=ds) for ds in datasets
        ]
        legend_handles.append(
            plt.Line2D(
                [0],
                [0],
                marker="D",
                color="gray",
                linestyle="None",
                markeredgecolor="black",
                markersize=7,
                label="true value",
            )
        )
        ax_euler.legend(handles=legend_handles, fontsize=10, loc="upper right", ncol=2)

        plt.tight_layout()
        out_path = out_dir / f"calib_params_{method}.pdf"
        plt.savefig(out_path, bbox_inches="tight")
        print(f"Saved calibration parameter plot to {out_path}")
        # plt.show()


def get_factories():
    all_datasets = pygril.dataset.datasets_gril(
        dataset_dirs={
            "gazebo": Path("/home/datasets/gazebo"),
            "m2dgr": Path("/home/datasets/M2DGR"),
        }
    )
    factories = {
        key: functools.partial(
            GrilOrchestrator,
            lidar_topics=["/velodyne_points"],
            imu_topic="/handsfree/imu",
            ground_truth_calibration_alignment="hand-eye",
            unknown_gt_orientation=True,
        )
        for key in all_datasets["m2dgr"].keys()
    }
    for key in all_datasets["gazebo"].keys():
        factories[key] = functools.partial(
            GrilOrchestrator,
            lidar_topics=["/velodyne_points"],
            imu_topic="/imu/data",
            ground_truth_calibration_alignment="vehicle",
            unknown_gt_orientation=True,
        )
    return factories


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument(
        # "--datasets", nargs="+", default=["gate_01", "hall_04", "gazebo_full_calib"]
        "--datasets",
        nargs="+",
        default=["gazebo_full_calib"],
    )
    args = parser.parse_args()
    test_gril_calib(dataset_ids=args.datasets)
