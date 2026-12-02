"""Command-line overrides shared by the analyze and sweep tools."""

import argparse
import copy

from .config import EkfConfig, ObservationMode


def add_noise_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--range-sigma", type=float, default=None, help="[m] std of one range")
    parser.add_argument(
        "--position-sigma", type=float, default=None, help="[m] std of tag_pose x, y"
    )
    parser.add_argument("--wheel-noise", type=float, default=None, help="k [m^0.5] wheel noise")
    parser.add_argument("--tag-height", type=float, default=None, help="[m] fixed tag height")


def base_config(args: argparse.Namespace) -> EkfConfig:
    config = EkfConfig()
    noise_overrides = {
        "range_sigma": args.range_sigma,
        "position_sigma": args.position_sigma,
        "wheel_noise": args.wheel_noise,
    }
    for key, value in noise_overrides.items():
        if value is not None:
            setattr(config.noise, key, value)
    if args.tag_height is not None:
        config.localization.tag_height = args.tag_height
    return config


def per_mode(config: EkfConfig) -> list:
    """One config per T1 variant, otherwise identical."""
    configs = []
    for mode in (ObservationMode.RANGES, ObservationMode.TAG_POSE):
        variant = copy.deepcopy(config)
        variant.mode = mode
        configs.append(variant)
    return configs


def describe(config: EkfConfig) -> str:
    noise, init, gate = config.noise, config.init, config.gate
    return (
        f"Settings: range σ = {noise.range_sigma} m, tag_pose σ = {noise.position_sigma} m, "
        f"wheel noise k = {noise.wheel_noise} m^0.5, "
        f"tag height = {config.localization.tag_height} m, gate p = {gate.probability}, "
        f"init after {init.min_fixes} fixes spanning ≥ {init.min_extent} m."
    )
