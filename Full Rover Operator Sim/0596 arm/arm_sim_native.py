"""Optional compiled bounded least-squares step used by the jog controller."""

import ctypes as ct
import os
from pathlib import Path

import numpy as np


def load_kernel():
    explicit = os.environ.get("TERRA_ARM_JOG_LIBRARY")
    names = ("terra_arm_jog.dll", "libterra_arm_jog.so", "libterra_arm_jog.dylib")
    here = Path(__file__).resolve().parent
    candidates = [Path(explicit)] if explicit else [here / name for name in names]
    if not explicit:
        for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
            if prefix:
                candidates.extend(Path(prefix) / "lib" / name for name in names)
    pointer = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
    for candidate in candidates:
        if candidate.is_file():
            fn = ct.CDLL(str(candidate)).terra_arm_bounded_step
            fn.argtypes = [pointer] * 5
            fn.restype = None
            return fn
    if explicit:
        raise FileNotFoundError(explicit)
    return None


KERNEL = load_kernel()


def bounded_step(jacobian, error, lower, upper):
    """Minimize Cartesian residual with damping and a box in joint-step space."""
    if KERNEL is not None:
        output = np.empty(3)
        KERNEL(np.ascontiguousarray(jacobian), error, lower, upper, output)
        return output
    hessian = jacobian.T @ jacobian + np.eye(3) * .003**2
    rhs = jacobian.T @ error
    step = np.linalg.solve(hessian, rhs)
    if np.all((step >= lower) & (step <= upper)):
        return step

    np.clip(step, lower, upper, out=step)
    for _ in range(8):
        for i in range(3):
            value = step[i] + (rhs[i] - hessian[i] @ step) / hessian[i, i]
            step[i] = max(lower[i], min(upper[i], value))
    return step
