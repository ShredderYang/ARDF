import numpy as np


def calculate_slope_intercept(x_points, y_points):
    """
    Calculate the slope m and intercept b of the linear regression from the given data points.

    :param x_points: A list or array of x-coordinates
    :param y_points: A list or array of y-coordinates
    :return: 斜率m和截距b
    """
    # Make sure the input is a NumPy array
    x = np.array(x_points)
    y = np.array(y_points)

    # Calculate the slope m and the intercept b
    A = np.vstack([x, np.ones(len(x))]).T
    m, b = np.linalg.lstsq(A, y, rcond=None)[0]

    return m, b


def predict_y(m, b, x):
    """
    Predict the value of y for a given point x based on the slope m and the intercept b.

    :param m: slope
    :param b: intercept
    :param x: Input x-coordinate
    :return: Predicted y-value
    """
    return m * x + b


def calculate_mse(y_true, y_pred):
    """
    Calculate the mean square error between the predicted value y_pred and the true value y_true.

    :param y_true: True y-coordinate
    :param y_pred: Predicted y-coordinate
    :return: mean square error
    """
    result = [(a - b)**2 for a, b in zip(y_true, y_pred)]
    return np.mean(result)