"""Reconstruct the selected onsite actor from T3 and its two changed arrays."""

import argparse
from pathlib import Path

import numpy as np


def restore(base_path, overlay_path, output_path):
    with np.load(base_path, allow_pickle=False) as base, np.load(overlay_path, allow_pickle=False) as overlay:
        if set(overlay.files) != {'body_3_w', 'body_3_b'}:
            raise ValueError('Expected exactly the onsite actor output weights and bias')
        arrays = {name: base[name] for name in base.files}
        for name in overlay.files:
            replacement = overlay[name]
            if (replacement.shape != arrays[name].shape or replacement.dtype != arrays[name].dtype
                    or not np.isfinite(replacement).all()):
                raise ValueError(f'Incompatible onsite weights for {name}')
            arrays[name] = replacement
        np.savez_compressed(output_path, **arrays)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for argument in ('base', 'overlay', 'output'):
        parser.add_argument(argument, type=Path)
    args = parser.parse_args()
    restore(args.base, args.overlay, args.output)


if __name__ == '__main__':
    main()
