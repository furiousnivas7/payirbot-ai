"""
PayirBot - is this photo a plant leaf, and have we seen this photo before?

Both checks are deliberately simple and run in a few milliseconds on the Pi.

looks_like_leaf(): the disease model always answers with one of its 49
classes, even for a wall or a hand (it said "Northern Leaf Blight, 95%" for
a wooden post). So before the model runs, the photo must contain enough
plant colour: green, or the yellow/olive of a diseased leaf. Measured on the
dataset: about 90% of leaf photos have more than 12% plant colour; walls,
wood, skin and floors have less. It is a colour test, not a plant detector:
a green T-shirt passes, and a brown dead leaf fails.

image_hash(): a 64-bit difference hash (dHash) of the photo. Photos of the
same scene give hashes a few bits apart even after small changes in light,
so a near-identical photo can be matched to a result already in the database.
"""

import numpy as np

# Pillow HSV hue runs 0-255: ~43 is yellow, ~85 green, ~128 cyan.
PLANT_HUE_MIN = 25          # orange-yellow (diseased / yellowing leaves)
PLANT_HUE_MAX = 120         # blue-green
PLANT_MIN_SATURATION = 50   # greys (walls, concrete) are not plant colour
PLANT_MIN_VALUE = 40        # nor are near-black pixels
MIN_PLANT_FRACTION = 0.12   # less than 12% plant colour -> "no plant leaf"

NOT_A_PLANT = "Not a plant"

SAME_PHOTO_MAX_BITS = 5     # hashes this close (of 64 bits) = the same photo


def plant_colour_fraction(image):
    """Share of pixels (0-1) that have a leaf colour."""
    small = image.convert("RGB")
    small.thumbnail((160, 160))
    hsv = np.asarray(small.convert("HSV")).astype(np.int16)
    hue, sat, val = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    plant = ((hue >= PLANT_HUE_MIN) & (hue <= PLANT_HUE_MAX)
             & (sat >= PLANT_MIN_SATURATION) & (val >= PLANT_MIN_VALUE))
    return float(plant.mean())


def leaf_problem(image, min_fraction=MIN_PLANT_FRACTION):
    """Why `image` is not a plant leaf, or None if it looks like one."""
    fraction = plant_colour_fraction(image)
    if fraction < min_fraction:
        return (f"{NOT_A_PLANT}: only {fraction * 100:.0f}% leaf colour in the photo "
                f"(a plant needs {min_fraction * 100:.0f}%) - the model was not run")
    return None


def is_not_plant(reason):
    """True if a rejection reason came from leaf_problem()."""
    return bool(reason) and reason.startswith(NOT_A_PLANT)


def image_hash(image):
    """64-bit difference hash as 16 hex characters."""
    gray = image.convert("L").resize((9, 8))
    pixels = np.asarray(gray, dtype=np.int16)
    bits = (pixels[:, 1:] > pixels[:, :-1]).flatten()
    value = 0
    for bit in bits:
        value = (value << 1) | int(bit)
    return f"{value:016x}"


def hash_distance(a, b):
    """Number of differing bits between two hashes from image_hash()."""
    return bin(int(a, 16) ^ int(b, 16)).count("1")
