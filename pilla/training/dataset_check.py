from __future__ import annotations

from pathlib import Path


def check_yolo_dataset(root: str | Path) -> dict:
    """Basic YOLO dataset structure check.

    Expects: images/ and labels/ with matching stems, and optionally data.yaml.
    """
    root = Path(root)
    result = {"root": str(root), "exists": root.exists(), "images": 0, "labels": 0, "missing_labels": [], "missing_images": [], "ok": False}
    if not root.exists():
        return result

    img_exts = {".jpg", ".jpeg", ".png", ".bmp"}
    images = [p for p in root.rglob("*") if p.suffix.lower() in img_exts and "images" in p.parts]
    labels = [p for p in root.rglob("*.txt") if "labels" in p.parts]

    img_stems = {p.stem for p in images}
    lbl_stems = {p.stem for p in labels}

    result["images"] = len(images)
    result["labels"] = len(labels)
    result["missing_labels"] = sorted(list(img_stems - lbl_stems))[:20]
    result["missing_images"] = sorted(list(lbl_stems - img_stems))[:20]
    result["ok"] = len(images) > 0 and len(result["missing_labels"]) == 0
    return result
