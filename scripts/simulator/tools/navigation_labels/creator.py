"""
Circular 16-bit marker generator for fliftbot navigation system.

This module creates circular markers with binary encoding around the perimeter
for robot navigation and localization purposes.
"""

from typing import Literal, Optional
import numpy as np
import cv2
from random import randint
import os
os.sys.path.append(os.path.dirname(__file__))
from hamming import encode

def prepare_code(code: str):
    raz = 15 - len(code)
    i = ''
    ins = f'{i:0{raz}}'
    new_code = '1' + ins + code

    return new_code

def code_to_binary_string(code: int) -> str:
    return prepare_code(format(encode(code), 'b'))

def create_marker_list(num_bits: int) -> list:
    if num_bits > 16:
        raise ValueError("Number of bits must be 16 or less to fit in a uint16.")
    indices = np.arange(0, 2 ** num_bits, dtype=np.uint16)

    i = 0
    while i < len(indices):
        if i == indices[i]:
            for j in range(num_bits):
                # print(f"Marker index {((i << j) | (i >> (num_bits - j))) & ((1 << num_bits) - 1):0{num_bits}b}")
                indices[((i << j) | (i >> (num_bits - j))) & ((1 << num_bits) - 1)] = i
                # print(f"Marker with bits {((i << j) | (i >> (num_bits - j))) & ((1 << num_bits) - 1):0{num_bits}b} (decimal {((i << j) | (i >> (num_bits - j))) & ((1 << num_bits) - 1)}) is the same as marker with bits {i:0{num_bits}b} (decimal {i}).")
        i += 1
    return sorted(list(set(indices)))


def create_marker_image(radius: int,
                        code: str | int,
                        bits: int,
                        allow_padding: bool = True,
                        center_type: Literal["slice", "circle"] = "slice",
                        encode_1_to: Literal["black", "white"] = "black") -> np.ndarray:
    """Create a circular marker image as a NumPy array.

    This is the core drawing logic extracted from :func:`draw_labels` so it can
    be reused without touching the filesystem. The image is returned in BGR
    format (OpenCV convention).

    Args:
        radius: Radius of the marker in pixels. Total image size will be
            ``2 * radius x 2 * radius``.
        code: Binary string or integer representing the marker code.
        bits: Number of bits in the marker code.
        allow_padding: If True, allows the code to be shorter than `bits` and pads with leading zeros.
        center_type: Type of center identification element. "slice" for a 45-degree white arc, "circle" for a solid white circle.
        encode_1_to: Color to encode '1' bits. "black" for black, "white" for white.

    Returns:
        np.ndarray: The generated marker image in BGR format.
    """
    # Validate input code
    if isinstance(code, (int, np.integer)):
        code = format(code, f"0{bits}b")
    if len(code) != bits:
        if allow_padding and len(code) < bits:
            code = code.zfill(bits)
        else:
            raise ValueError(f"Code must be exactly {bits} characters long, got {len(code)}")
    if not all(c in "01" for c in code):
        raise ValueError("Code must contain only '0' and '1' characters")

    # Calculate marker geometry
    R = radius  # Outer radius
    Rs = int(0.85 * radius)  # Data ring radius (85% of outer radius)
    r = int(0.35 * radius)  # Center circle radius (35% of outer radius)

    # Convert string code to list of integers for processing
    cod = [int(c) for c in code]

    # Create white background image (BGR format)
    img = np.full((R * 2, R * 2, 3), 255, dtype=np.uint8)

    # Draw the base marker structure
    # 1. Black outer circle (marker boundary)
    cv2.circle(img, (R, R), R, (0, 0, 0), -1)

    # 2. White data region circle
    if encode_1_to == "black":
        cv2.circle(img, (R, R), Rs, (255, 255, 255), -1)
    else:
        cv2.circle(img, (R, R), R, (0, 0, 0), -1)

    # Draw the binary encoding around the perimeter
    # Each bit occupies 360 / bits degrees of the circle
    angle_per_bit = 360 / bits
    current_angle = 0

    for bit_value in cod:
        start_angle = current_angle
        end_angle = current_angle + angle_per_bit

        # Draw segment for '1' bits (leave background color for '0' bits)
        if bit_value == 1:
            cv2.ellipse(
                img,
                (R, R),
                (Rs + 2, Rs + 2),
                0,
                start_angle,
                end_angle,
                (0, 0, 0) if encode_1_to == "black" else (255, 255, 255),
                -1,
            )

        current_angle = end_angle

    # Draw center identification elements
    # 1. Black center circle
    cv2.circle(img, (R, R), r, (0, 0, 0), -1)

    # 2. White orientation indicator (45-degree arc from 0° to 45°)
    # This helps determine marker orientation during detection
    if center_type == "slice":
        cv2.ellipse(img, (R, R), (r, r), 0, 0, 45, (255, 255, 255), -1)
    elif center_type == "circle":
        cv2.circle(img, (R, R), r // 3, (255, 255, 255), -1)

    return img

class Marker:
    def __init__(self,
                 code: int,
                 radius: int = 64,
                 blur: Optional[float] = None,
                 rotate: Optional[float | str] = None,
                 bits: int = 16,
                 center_type: Literal["slice", "circle"] = "slice",
                 encode_1_to: Literal["black", "white"] = "black",
                 use_hamming: bool = True,
                 label: Optional[str] = None):
        self.code = code
        self.radius = radius
        if use_hamming:
            self.binary_code = code_to_binary_string(code)
        else:
            self.binary_code = format(code, f"0{bits}b")
        self.image = create_marker_image(radius,
                                         self.binary_code,
                                         bits=bits,
                                         center_type=center_type,
                                         encode_1_to=encode_1_to)
        # if we have label, we show it in grey at the top left corner of the image
        if label is not None:
            font_scale = max(0.5, 0.8 * radius / 256)
            thickness = max(1, int(2 * radius / 192))
            margin = max(8, int(10 * radius / 256))
            line_height = max(20, int(30 * radius / 256))
            if len(label) > 6:
                # split the label into at most 2 lines if it's too long, if any fragment is longer than 6 characters,
                # we truncate it to 6 characters
                spacers = [' ', '_', '->']
                for spacer in spacers:
                    if spacer in label:
                        parts = label.split(spacer)
                        # we add the spacer back to the end of each part except the last one
                        parts = [part + spacer if i < len(parts) - 1 else part for i, part in enumerate(parts)]
                        break
                else:
                    parts = [label[i:i+6] for i in range(0, len(label), 6)]
                for i, part in enumerate(parts[:2]):
                    part = part[:6]  # truncate to 6 characters if needed
                    cv2.putText(self.image, part, (margin, line_height * (i + 1)), cv2.FONT_HERSHEY_SIMPLEX, font_scale, (160, 160, 160), thickness)

            else:
                cv2.putText(self.image, label, (margin, line_height), cv2.FONT_HERSHEY_SIMPLEX, font_scale, (160, 160, 160), thickness)
        if blur is not None:
            mask_size = int(blur * radius * 2) * 2 + 1
            self.image = cv2.GaussianBlur(self.image, (mask_size, mask_size),  int(blur * radius))
        if rotate is not None:
            # rotate can be a float (degrees) or a string like 'random'
            if isinstance(rotate, str) and rotate.lower() == 'random':
                angle = randint(0, 360)
            elif isinstance(rotate, (int, float)):
                angle = rotate % 360
            else:
                raise ValueError("rotate must be a float (degrees) or 'random'")
            # Rotate the image around its center
            M = cv2.getRotationMatrix2D((self.radius, self.radius), angle, 1)
            self.image = cv2.warpAffine(self.image, M, (self.radius * 2, self.radius * 2), borderValue=(255, 255, 255))


def draw_labels(radius: int, code: str, name: str) -> str:
    """
    Generate a circular 16-bit marker with binary encoding around the perimeter.

    Creates a circular marker consisting of:
    - Black outer circle (background)
    - White inner circle (data region)
    - 16 segments around the perimeter encoding binary data
    - Black center circle with white orientation indicator
    - Random rotation for data augmentation

    Args:
        radius (int): Radius of the marker in pixels. Total image size will be 2*radius x 2*radius.
        code (str): Binary string representing the 16-bit code (e.g., '1011101101101010').
                   Each character should be '0' or '1'.
        name (str): Base name for the output file (without extension).

    Returns:
        str: Final filename of the generated marker image (includes rotation and random suffix).

    Raises:
        ValueError: If code length is not exactly 16 characters or contains non-binary characters.
    """
    # Create base marker image
    img = create_marker_image(radius, code)

    # Apply random rotation for data augmentation
    # This helps train detection algorithms to be rotation-invariant
    rotation_choice = randint(0, 3)
    if rotation_choice == 0:
        img = cv2.rotate(img, cv2.ROTATE_90_CLOCKWISE)
    elif rotation_choice == 1:
        img = cv2.rotate(img, cv2.ROTATE_180)
    elif rotation_choice == 2:
        img = cv2.rotate(img, cv2.ROTATE_90_COUNTERCLOCKWISE)
    # rotation_choice == 3: no rotation (0 degrees)

    # Generate unique filename with rotation and random identifier
    final_name = f"{name}_rot{rotation_choice * 90}deg_{randint(0, 1000)}"
    output_path = f"images/{final_name}.jpeg"

    # Save the generated marker
    cv2.imwrite(output_path, img)

    return final_name


if __name__ == "__main__":
    # Example usage: Generate a test marker with 16-bit code
    try:
        marker = Marker(code=0b1011101101101010,
                        radius=255,
                        bits=16,
                        center_type="slice",
                        encode_1_to="black",
                        use_hamming=False,
                        label="0001")
        image = marker.image
        # save the image to the directory of the script with the name "test_marker.jpeg"
        cv2.imwrite(os.path.join(os.path.dirname(__file__), "test_marker.jpeg"), image)
        print(f"Generated marker: test_marker.jpeg")
    except ValueError as e:
        print(f"Error generating marker: {e}")
    except Exception as e:
        print(f"Unexpected error: {e}")
