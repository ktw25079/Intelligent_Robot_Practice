"""Decide whether the A-station lift may start, without depending on ROS."""
import math


def confirm_a_grasp(goal, threshold, read_jaw, retry, logger):
    """Return the verified pick pose, or fail before lifting an empty gripper."""
    if not math.isfinite(threshold):
        raise ValueError("Invalid A empty-hand threshold")
    for attempt in ("grasp", "retry"):
        jaw = read_jaw()
        if not math.isfinite(jaw):
            raise RuntimeError("Invalid A gripper reading")
        if jaw >= threshold:
            logger.info(f"A {attempt} holds the object (jaw {jaw:.5f} m)")
            return goal
        if attempt == "retry":
            raise RuntimeError(f"A grasp still empty after the retry (jaw {jaw:.5f} m)")
        logger.warn(f"A grasp empty (jaw {jaw:.5f} m); opening and trying once more")
        goal = retry(goal)
