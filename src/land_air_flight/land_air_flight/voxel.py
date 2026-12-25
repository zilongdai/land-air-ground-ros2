"""Height ramp shared by the exported figures and the live RViz scene."""
import numpy as np


def layer_colors(world):
    """Map occupied layer centres to one common physical height scale."""
    ramp = np.array([(234, 49, 39), (255, 210, 19), (30, 203, 70),
                     (0, 204, 216), (41, 85, 237), (168, 36, 211)])
    top = int(np.flatnonzero(world.raw.any(axis=(0, 1)))[-1])
    z = (np.arange(top + 1) + .5) * world.p.resolution
    levels = np.linspace(z[0], z[-1], len(ramp))
    return np.column_stack([np.interp(z, levels, channel) for channel in ramp.T])


def surface_grid(world):
    """Merge collinear voxel edges into line segments for RViz."""
    for axis in range(3):
        # A grid edge is on the surface when its four neighbouring cells
        # include both occupied and empty space.
        cells = np.moveaxis(world.raw, axis, 0)
        padded = np.pad(cells, ((0, 0), (1, 1), (1, 1))).astype(np.int8)
        count = (padded[:, :-1, :-1] + padded[:, 1:, :-1] +
                 padded[:, :-1, 1:] + padded[:, 1:, 1:])
        visible = (count > 0) & (count < 4)
        ends = np.diff(visible, axis=0, prepend=False, append=False)
        for j, k, i in np.argwhere(ends.transpose(1, 2, 0)):
            point = [j, k]
            point.insert(axis, i)
            yield np.array(point) * world.p.resolution
