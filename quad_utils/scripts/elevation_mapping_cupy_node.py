#!/usr/bin/python3
"""Entry point for elevation_mapping_cupy inside quad-sdk.

Runs the upstream node unchanged, except for one substitution: upstream builds
its traversability filter with PyTorch and moves it to the GPU
(`get_filter_torch(...).cuda()`), which needs a CUDA build of PyTorch. The
robot image only carries a CPU build, so the same 4-layer filter is evaluated
here with CuPy instead. The weights and the arithmetic are identical.

The shebang is /usr/bin/python3 on purpose. The robot image puts /opt/venv
first on PATH and that venv carries NumPy 2, while the system cv2 / scipy /
cv_bridge that the mapper imports are built against NumPy 1.x.
"""
import numpy as np


def dilated_kernels(weights, dilation):
    """Expand (C, 1, 3, 3) conv weights into C dense kernels with holes.

    A 3x3 kernel with dilation d touches the same pixels as a dense
    (2d+1)x(2d+1) kernel that is zero everywhere except every d-th tap.
    """
    weights = np.asarray(weights, dtype=np.float32)
    size = 2 * dilation + 1
    out = np.zeros((weights.shape[0], size, size), dtype=np.float32)
    out[:, ::dilation, ::dilation] = weights[:, 0, :, :]
    return out


def traversability(elevation, kernels, w_out, correlate, xp):
    """exp(-sum_c w_out[c] * |elevation (*) kernel_c|), cropped by 3 cells.

    Equivalent to upstream's TraversabilityFilter: three valid 3x3 convolutions
    (dilation 1, 2, 3), cropped to a common (H-6, W-6) window, absolute value,
    1x1 output convolution, exp(-x).
    """
    acc = xp.zeros(elevation.shape, dtype=xp.float32)
    for kernel, weight in zip(kernels, w_out):
        acc += weight * xp.abs(
            correlate(elevation, kernel, mode="constant", cval=0.0))
    return xp.exp(-acc)[3:-3, 3:-3]


def get_filter_cupy(w1, w2, w3, w_out):
    import cupy as cp
    from cupyx.scipy.ndimage import correlate

    kernels = [
        cp.asarray(k)
        for w, d in ((w1, 1), (w2, 2), (w3, 3))
        for k in dilated_kernels(w, d)
    ]
    out_weights = [float(v) for v in np.asarray(w_out).reshape(-1)]
    if len(kernels) != len(out_weights):
        raise ValueError(
            f"Traversability weights mismatch: {len(kernels)} kernels, "
            f"{len(out_weights)} output weights")

    def traversability_filter(elevation_cupy):
        elevation = elevation_cupy.astype(cp.float32, copy=False)
        out = traversability(elevation, kernels, out_weights, correlate, cp)
        # Upstream returns an NCHW tensor and reshapes it with shape[2:].
        return out[None, None, :, :]

    return traversability_filter


def main():
    import elevation_mapping_cupy.elevation_mapping as elevation_mapping

    # ElevationMap.__init__ looks this name up at call time.
    elevation_mapping.get_filter_torch = get_filter_cupy

    from elevation_mapping_cupy.elevation_mapping_node import main as node_main

    node_main()


if __name__ == "__main__":
    main()
