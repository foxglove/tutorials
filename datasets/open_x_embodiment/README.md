---
title: "Visualize Open X-Embodiment dataset"
blog_post_url: "https://foxglove.dev/blog/foxglove-open-x-embodiment-visualization"
short_description: "Use Foxglove SDK to visualize berkeley_autolab_ur5 dataset"
---
# Visualizing Open X-Embodiment datasets in Foxglove

These are the tutorial files that show how you can visualize Open-X Embodiment dataset in Foxglove.

To execute the script, you will need to install the following Python dependencies:

```
pip install tensorflow gcsfs foxglove-sdk tensorflow_datasets "numpy<2.6"
```

The NumPy limit is there because TensorFlow 2.22.1 fails to import with NumPy 2.6.0. You can drop it once TensorFlow supports NumPy 2.6.

We include a layout `foxglove_tutorials/open_x_embodiment/layouts/berkeley_autloab_ur5_layout.json` that you can use to view all the data that we included in the tutorial.

## Running the script

1. Run the Python script: `python3 visualize_berkeley_autolab_ur5.py`
2. In Foxglove, open a remote connection to `ws://localhost:8765`
3. Arrange panels to visualize the data, or use the layout included in this tutorial: `open_x_embodiment/layouts/berkeley_autloab_ur5_layout.json`
