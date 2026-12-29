---
title: "Analyze Your Robotics Data with Jupyter Notebooks"
blog_post_url: "https://foxglove.dev/blog/analyze-your-robotics-data-with-jupyter-notebooks"
short_description: "Load and analyze data in Jupyter Notebooks using Foxglove Data Management"
colab_url: "https://colab.research.google.com/github/foxglove/tutorials/blob/main/jupyter_notebooks/data_platform/FoxgloveDataPlatform.ipynb"
---
# Jupyter notebook examples with Foxglove Data Management

This is a juypter notebook sample showing how to load and analyze data using [Foxglove Data Management](https://foxglove.dev/product/data-management).

## Run in Colab or Binder

Launch the sample notebook directly in Colab or Binder.

[![Open In Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/foxglove/tutorials/blob/main/jupyter_notebooks/data_platform/FoxgloveDataPlatform.ipynb)

[![Binder](https://mybinder.org/badge_logo.svg)](https://mybinder.org/v2/gh/foxglove/tutorials/HEAD?labpath=jupyter_notebooks%2Fdata_platform%2FFoxgloveDataPlatform.ipynb)

## Run in Docker

Alternatively you can launch the notebook locally via docker:

```
docker build . -f NotebookDockerfile -t jupyter-data-platform
docker run -it --rm -p 127.0.0.1:8888:8888 jupyter-data-platform
```

Then open the `http://127.0.0.1:8888/lab?token=...` link that Jupyter prints, and open `FoxgloveDataPlatform.ipynb` from the file list.

## Run locally with pipenv

To run the notebook directly use following commands:

```bash
pip install pipenv
pipenv install
pipenv run jupyter-lab
```

## Stay in touch

Join our [Discord](https://foxglove.dev/community) to ask questions, share feedback, and stay up to date on what our team is working on.
