#!/usr/bin/env python3
"""Regenerate QR barcodes with higher quality and better contrast."""

from pathlib import Path
import qrcode

OUTPUT_DIR = Path(__file__).resolve().parent.parent / "simulation" / "models" / "barcodes" / "textures"

SIDES = {
    "L": "God is good!",
    "R": "All the time",
}

SECTIONS = 12
LEVELS = 2
IMG_W, IMG_H = 400, 300


def generate_qr_hq(data: str, path: Path) -> None:
    """Generate high-quality QR code with better contrast."""
    qr = qrcode.QRCode(
        version=3,  # Increased from 2
        error_correction=qrcode.constants.ERROR_CORRECT_H,
        box_size=15,  # Increased from 10 for larger modules
        border=4,  # Increased from 2
    )
    qr.add_data(data)
    qr.make(fit=True)

    # Create image with high contrast
    qr_img = qr.make_image(fill_color="black", back_color="white").convert("RGB")

    # Scale up QR code more aggressively for better visibility
    from PIL import Image
    canvas = Image.new("RGB", (IMG_W, IMG_H), "white")
    qr_w, qr_h = qr_img.size
    scale = min((IMG_W - 10) / qr_w, (IMG_H - 10) / qr_h)  # Smaller margins
    new_size = (int(qr_w * scale), int(qr_h * scale))
    qr_img = qr_img.resize(new_size, Image.NEAREST)  # Use NEAREST for crisp edges

    x_off = (IMG_W - new_size[0]) // 2
    y_off = (IMG_H - new_size[1]) // 2
    canvas.paste(qr_img, (x_off, y_off))

    # Increase contrast with ImageEnhance
    from PIL import ImageEnhance
    enhancer = ImageEnhance.Contrast(canvas)
    canvas = enhancer.enhance(2.0)  # Double the contrast

    canvas.save(path, "PNG")


def main() -> None:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    count = 0
    for side, message in SIDES.items():
        for section in range(1, SECTIONS + 1):
            for level in range(1, LEVELS + 1):
                label = f"barcode_{side}_{section:02d}_{level}"
                payload = f"{message} | {label}"
                filename = f"{label}.png"
                generate_qr_hq(payload, OUTPUT_DIR / filename)
                count += 1

    print(f"Regenerated {count} high-quality QR codes in {OUTPUT_DIR}")


if __name__ == "__main__":
    main()
