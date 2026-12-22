"""Small quantile summaries shared by runtime presentation and offline evaluation."""

import numpy as np


def summary(values):
    return (
        None
        if not values
        else dict(zip(('median', 'p95', 'max'), map(float, np.quantile(values, [0.5, 0.95, 1]))))
    )
