#!/usr/bin/env python3
from pathlib import Path
import pygril.dataset
import pygril.orchestration as py_orchestration
import estimation_evaluation_toolbox.plotting as estplot
import estimation_evaluation_toolbox.datasets as est_datasets


def test_systematically():
    all_datasets = pygril.dataset.datasets_gril(
        dataset_dirs={
            "prov": Path("/home/datasets/provectus/data/"),
        }
    )
    ds: est_datasets.BagDataset = all_datasets["prov"]["ditches-Charlie8"]
    estplot.plot_timestamps(ds.timestamps())


if __name__ == "__main__":
    test_systematically()
