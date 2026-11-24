"""Numerical inference for the learned phase-conditioned Q1 controller."""

import numpy as np
from numpy.polynomial.chebyshev import chebvander


def phase_basis(block_steps, degree):
    return chebvander(np.linspace(-1., 1., block_steps), degree)


class TrainedController:
    def __init__(self, arrays, open_loop=False):
        self.coefficients = arrays["nominal_coefficients"]
        self.error_scale = arrays["error_scale"]
        self.weight = arrays["feedback_weight"]
        self.correction_limit = float(arrays["correction_limit_rad"])
        self.basis = phase_basis(int(arrays["block_steps"]), self.coefficients.shape[1] - 1)
        self.open_loop = open_loop

    def nominal(self, phase, micro):
        return self.basis[micro] @ self.coefficients[phase]

    def feedback(self, phase, error):
        if self.open_loop:
            return np.zeros(self.weight.shape[1])
        correction = self.weight[phase] @ (error / self.error_scale)
        return np.clip(correction, -self.correction_limit, self.correction_limit)
