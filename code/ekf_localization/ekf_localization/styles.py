"""Line styles: lab 3 styles for its methods, new ones for the EKFs."""

from beacon_localization.styles import style_for as lab3_style

EKF_STYLES = {
    "EKF baseline (ranges)": dict(color="magenta", linestyle="-", linewidth=2.5),
    "EKF simple (tag_pose)": dict(color="deepskyblue", linestyle="-", linewidth=1.5),
}
FIT_SUFFIX = " ["


def style_for(name: str) -> dict:
    if name in EKF_STYLES:
        return EKF_STYLES[name]
    return lab3_style(name.split(FIT_SUFFIX)[0])
