"""
Skrip Otomatis Persiapan Dataset Smart Parking (Edge Impulse FOMO)
==================================================================
Mengumpulkan dan memfilter ~150-200 gambar kelas `car` dan ~150-200 gambar
kelas `person`, menormalisasi label hanya menjadi `car` dan `person`,
melakukan resize proporsional agar ringan diunggah, dan menghasilkan file
anotasi native Edge Impulse (`bounding_boxes.labels`) siap upload.

Sumber dataset yang didukung:
1. COCO 2017 Validation/Train (DEFAULT - tanpa API key, hanya unduh gambar
   yang lolos filter langsung dari server resmi COCO).
2. Kaggle Dataset berformat YOLO/COCO (OPSIONAL - untuk menambahkan gambar
   mobil sudut atas/miring dari dataset parkir seperti PKLot / VisDrone).

Cara pakai cepat (COCO otomatis, 180 car + 180 person):
    pip install -r requirements.txt
    python prepare_edge_impulse_dataset.py --car-count 180 --person-count 180

Cara pakai tambahan dari Kaggle (opsional, setelah setup ~/.kaggle/kaggle.json):
    python prepare_edge_impulse_dataset.py --source kaggle --kaggle-dataset ammarnassanalhajali/pklot-dataset --car-count 180
"""

from __future__ import annotations

import argparse
import json
import random
import shutil
import subprocess
import sys
import zipfile
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
from typing import Any

import requests
from PIL import Image
from tqdm import tqdm

COCO_ANNOTATIONS_ZIP_URL = (
    "http://images.cocodataset.org/annotations/annotations_trainval2017.zip"
)
COCO_VAL_ANNOTATIONS_FAST_URLS = (
    "https://huggingface.co/datasets/pcuenq/coco2017-instances/resolve/main/instances_val2017.json",
    "https://huggingface.co/datasets/merve/coco/resolve/main/annotations/instances_val2017.json",
)
COCO_TRAIN_ANNOTATIONS_FAST_URLS = (
    "https://huggingface.co/datasets/pcuenq/coco2017-instances/resolve/main/instances_train2017.json",
    "https://huggingface.co/datasets/merve/coco/resolve/main/annotations/instances_train2017.json",
)
COCO_VAL_IMAGE_BASE_URL = "http://images.cocodataset.org/val2017"
COCO_TRAIN_IMAGE_BASE_URL = "http://images.cocodataset.org/train2017"

COCO_CATEGORY_PERSON = 1
COCO_CATEGORY_CAR = 3

TARGET_IMAGE_MAX_SIZE = 480


def download_file(url: str, destination: Path) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    with requests.get(url, stream=True, timeout=60) as response:
        response.raise_for_status()
        total_bytes = int(response.headers.get("content-length", 0))
        with (
            open(destination, "wb") as file_handle,
            tqdm(
                total=total_bytes,
                unit="B",
                unit_scale=True,
                desc=destination.name,
            ) as progress,
        ):
            for chunk in response.iter_content(chunk_size=1024 * 256):
                if chunk:
                    file_handle.write(chunk)
                    progress.update(len(chunk))


def ensure_coco_annotations(cache_dir: Path, split: str) -> Path:
    annotation_filename = f"instances_{split}2017.json"
    annotation_path = cache_dir / "annotations" / annotation_filename
    if annotation_path.exists():
        return annotation_path

    fast_urls = (
        COCO_VAL_ANNOTATIONS_FAST_URLS
        if split == "val"
        else COCO_TRAIN_ANNOTATIONS_FAST_URLS
    )
    for fast_url in fast_urls:
        try:
            print(f"Mengunduh {annotation_filename} dari mirror cepat...")
            download_file(fast_url, annotation_path)
            return annotation_path
        except Exception as error:
            print(f"Mirror gagal ({error}), mencoba sumber berikutnya...")
            annotation_path.unlink(missing_ok=True)

    zip_path = cache_dir / "annotations_trainval2017.zip"
    if not zip_path.exists():
        print(f"Mengunduh anotasi COCO 2017 ke {zip_path}...")
        download_file(COCO_ANNOTATIONS_ZIP_URL, zip_path)

    print(f"Mengekstrak {annotation_filename}...")
    with zipfile.ZipFile(zip_path, "r") as archive:
        member_name = f"annotations/{annotation_filename}"
        archive.extract(member_name, path=cache_dir)

    return annotation_path


def is_valid_car_box(
    bbox: list[float],
    image_width: int,
    image_height: int,
    min_area_ratio: float = 0.02,
) -> bool:
    _, _, width, height = bbox
    image_area = float(image_width * image_height)
    box_area_ratio = (width * height) / image_area
    aspect_ratio = width / max(height, 1.0)
    return min_area_ratio <= box_area_ratio <= 0.70 and 0.6 <= aspect_ratio <= 3.2


def is_valid_person_box(
    bbox: list[float],
    image_width: int,
    image_height: int,
    min_area_ratio: float = 0.025,
) -> bool:
    _, _, width, height = bbox
    image_area = float(image_width * image_height)
    box_area_ratio = (width * height) / image_area
    aspect_ratio = height / max(width, 1.0)
    return min_area_ratio <= box_area_ratio <= 0.65 and 1.15 <= aspect_ratio <= 4.5


def select_coco_samples(
    annotation_path: Path,
    car_target: int,
    person_target: int,
    seed: int,
    strict_clean: bool = False,
) -> list[dict[str, Any]]:
    print(f"Membaca anotasi COCO dari {annotation_path}...")
    with open(annotation_path, "r", encoding="utf-8") as file_handle:
        coco = json.load(file_handle)

    images_by_id = {img["id"]: img for img in coco["images"]}
    annotations_by_image: dict[int, list[dict[str, Any]]] = {}

    for ann in coco["annotations"]:
        if ann.get("iscrowd", 0) == 1:
            continue
        category_id = ann["category_id"]
        if category_id not in (COCO_CATEGORY_CAR, COCO_CATEGORY_PERSON):
            continue
        annotations_by_image.setdefault(ann["image_id"], []).append(ann)

    car_candidates: list[dict[str, Any]] = []
    mixed_car_candidates: list[dict[str, Any]] = []
    person_candidates: list[dict[str, Any]] = []

    min_car_area = 0.08 if strict_clean else 0.02
    min_person_area = 0.08 if strict_clean else 0.025

    for image_id, anns in annotations_by_image.items():
        if strict_clean and len(anns) > 2:
            continue

        image_info = images_by_id[image_id]
        img_w = image_info["width"]
        img_h = image_info["height"]

        normalized_boxes: list[dict[str, Any]] = []
        car_count = 0
        person_count = 0
        skipped_small_object = False

        for ann in anns:
            bbox = ann["bbox"]
            cat_id = ann["category_id"]
            if cat_id == COCO_CATEGORY_CAR:
                if is_valid_car_box(bbox, img_w, img_h, min_car_area):
                    normalized_boxes.append(
                        {
                            "label": "car",
                            "x": bbox[0],
                            "y": bbox[1],
                            "width": bbox[2],
                            "height": bbox[3],
                        }
                    )
                    car_count += 1
                else:
                    skipped_small_object = True
            elif cat_id == COCO_CATEGORY_PERSON:
                if is_valid_person_box(bbox, img_w, img_h, min_person_area):
                    normalized_boxes.append(
                        {
                            "label": "person",
                            "x": bbox[0],
                            "y": bbox[1],
                            "width": bbox[2],
                            "height": bbox[3],
                        }
                    )
                    person_count += 1
                else:
                    skipped_small_object = True

        if not normalized_boxes or (strict_clean and skipped_small_object):
            continue

        sample = {
            "file_name": image_info["file_name"],
            "width": img_w,
            "height": img_h,
            "boxes": normalized_boxes,
            "car_count": car_count,
            "person_count": person_count,
        }

        if car_count >= 1 and person_count == 0:
            car_candidates.append(sample)
        elif car_count >= 1 and person_count >= 1:
            mixed_car_candidates.append(sample)
        elif person_count >= 1 and car_count == 0:
            person_candidates.append(sample)

    rng = random.Random(seed)
    rng.shuffle(car_candidates)
    rng.shuffle(mixed_car_candidates)
    rng.shuffle(person_candidates)

    car_candidates.sort(key=lambda item: item["car_count"], reverse=True)
    mixed_car_candidates.sort(key=lambda item: item["car_count"], reverse=True)
    selected_cars = car_candidates[:car_target]
    if len(selected_cars) < car_target:
        selected_cars.extend(
            mixed_car_candidates[: car_target - len(selected_cars)]
        )
    selected_persons = person_candidates[:person_target]

    print(
        f"Kandidat cocok -> car: {len(car_candidates)} (diambil {len(selected_cars)}), "
        f"person: {len(person_candidates)} (diambil {len(selected_persons)})"
    )
    return selected_cars + selected_persons


def resize_and_save_image_with_boxes(
    source_image: Image.Image,
    boxes: list[dict[str, Any]],
    output_path: Path,
    max_size: int = TARGET_IMAGE_MAX_SIZE,
) -> list[dict[str, Any]]:
    orig_w, orig_h = source_image.size
    scale = min(1.0, float(max_size) / float(max(orig_w, orig_h)))
    new_w = max(1, int(round(orig_w * scale)))
    new_h = max(1, int(round(orig_h * scale)))

    rgb_image = source_image.convert("RGB")
    if scale < 1.0:
        rgb_image = rgb_image.resize((new_w, new_h), Image.Resampling.LANCZOS)

    rgb_image.save(output_path, format="JPEG", quality=90)

    scaled_boxes: list[dict[str, Any]] = []
    for box in boxes:
        x = max(0, int(round(box["x"] * scale)))
        y = max(0, int(round(box["y"] * scale)))
        w = max(1, int(round(box["width"] * scale)))
        h = max(1, int(round(box["height"] * scale)))

        w = min(w, new_w - x)
        h = min(h, new_h - y)
        if w <= 2 or h <= 2:
            continue

        scaled_boxes.append(
            {
                "label": box["label"],
                "x": x,
                "y": y,
                "width": w,
                "height": h,
            }
        )

    return scaled_boxes


def download_and_process_coco_sample(
    sample: dict[str, Any],
    base_url: str,
    output_dir: Path,
) -> tuple[str, list[dict[str, Any]]] | None:
    file_name = sample["file_name"]
    prefix = "car" if sample["car_count"] > 0 else "person"
    output_name = f"{prefix}_{file_name}"
    output_path = output_dir / output_name
    url = f"{base_url}/{file_name}"

    try:
        response = requests.get(url, timeout=30)
        response.raise_for_status()
        from io import BytesIO

        with Image.open(BytesIO(response.content)) as img:
            scaled_boxes = resize_and_save_image_with_boxes(
                img, sample["boxes"], output_path
            )
            if not scaled_boxes:
                output_path.unlink(missing_ok=True)
                return None
            return output_name, scaled_boxes
    except Exception:
        output_path.unlink(missing_ok=True)
        return None


def prepare_from_coco(
    output_dir: Path,
    cache_dir: Path,
    car_target: int,
    person_target: int,
    split: str,
    seed: int,
    workers: int,
    strict_clean: bool = False,
) -> dict[str, list[dict[str, Any]]]:
    annotation_path = ensure_coco_annotations(cache_dir, split)
    samples = select_coco_samples(
        annotation_path, car_target, person_target, seed, strict_clean=strict_clean
    )
    base_url = (
        COCO_VAL_IMAGE_BASE_URL if split == "val" else COCO_TRAIN_IMAGE_BASE_URL
    )

    bounding_boxes: dict[str, list[dict[str, Any]]] = {}
    with ThreadPoolExecutor(max_workers=workers) as executor:
        futures = [
            executor.submit(
                download_and_process_coco_sample, sample, base_url, output_dir
            )
            for sample in samples
        ]
        for future in tqdm(
            as_completed(futures),
            total=len(futures),
            desc="Mengunduh & memproses gambar COCO",
        ):
            result = future.result()
            if result is not None:
                filename, boxes = result
                bounding_boxes[filename] = boxes

    return bounding_boxes


def normalize_label_name(raw_label: str) -> str | None:
    cleaned = raw_label.strip().lower()
    car_aliases = {
        "car",
        "cars",
        "vehicle",
        "space-occupied",
        "occupied",
        "sedan",
        "suv",
        "automobile",
    }
    person_aliases = {"person", "pedestrian", "people", "human", "man", "woman"}
    if cleaned in car_aliases:
        return "car"
    if cleaned in person_aliases:
        return "person"
    return None


def prepare_from_kaggle_coco(
    dataset_slug: str,
    output_dir: Path,
    cache_dir: Path,
    car_target: int,
    person_target: int,
    seed: int,
) -> dict[str, list[dict[str, Any]]]:
    kaggle_dir = cache_dir / "kaggle_raw" / dataset_slug.replace("/", "_")
    if not kaggle_dir.exists() or not any(kaggle_dir.iterdir()):
        kaggle_dir.mkdir(parents=True, exist_ok=True)
        print(f"Mengunduh dataset Kaggle '{dataset_slug}'...")
        subprocess.run(
            [
                "kaggle",
                "datasets",
                "download",
                "-d",
                dataset_slug,
                "-p",
                str(kaggle_dir),
                "--unzip",
            ],
            check=True,
        )

    coco_json_files = list(kaggle_dir.rglob("_annotations.coco.json")) + list(
        kaggle_dir.rglob("*coco*.json")
    )
    if not coco_json_files:
        raise FileNotFoundError(
            "Tidak ditemukan file anotasi COCO JSON di dataset Kaggle ini. "
            "Pastikan dataset memiliki format COCO (_annotations.coco.json)."
        )

    car_records: list[tuple[Path, list[dict[str, Any]]]] = []
    person_records: list[tuple[Path, list[dict[str, Any]]]] = []

    for json_path in coco_json_files:
        with open(json_path, "r", encoding="utf-8") as file_handle:
            data = json.load(file_handle)

        category_map: dict[int, str] = {}
        for cat in data.get("categories", []):
            normalized = normalize_label_name(cat.get("name", ""))
            if normalized:
                category_map[cat["id"]] = normalized

        images_by_id = {img["id"]: img for img in data.get("images", [])}
        anns_by_img: dict[int, list[dict[str, Any]]] = {}
        for ann in data.get("annotations", []):
            cat_id = ann.get("category_id")
            if cat_id in category_map:
                anns_by_img.setdefault(ann["image_id"], []).append(ann)

        for img_id, anns in anns_by_img.items():
            img_meta = images_by_id.get(img_id)
            if not img_meta:
                continue
            img_path = json_path.parent / img_meta["file_name"]
            if not img_path.exists():
                continue

            boxes: list[dict[str, Any]] = []
            has_car = False
            has_person = False
            for ann in anns:
                label = category_map[ann["category_id"]]
                bbox = ann["bbox"]
                boxes.append(
                    {
                        "label": label,
                        "x": bbox[0],
                        "y": bbox[1],
                        "width": bbox[2],
                        "height": bbox[3],
                    }
                )
                has_car = has_car or (label == "car")
                has_person = has_person or (label == "person")

            if has_car:
                car_records.append((img_path, boxes))
            elif has_person:
                person_records.append((img_path, boxes))

    rng = random.Random(seed)
    rng.shuffle(car_records)
    rng.shuffle(person_records)

    selected = car_records[:car_target] + person_records[:person_target]
    bounding_boxes: dict[str, list[dict[str, Any]]] = {}

    for index, (img_path, boxes) in enumerate(
        tqdm(selected, desc="Memproses gambar Kaggle")
    ):
        output_name = f"kaggle_{index:04d}_{img_path.stem}.jpg"
        output_path = output_dir / output_name
        with Image.open(img_path) as img:
            scaled = resize_and_save_image_with_boxes(img, boxes, output_path)
            if scaled:
                bounding_boxes[output_name] = scaled

    return bounding_boxes


def write_edge_impulse_labels(
    output_dir: Path, bounding_boxes: dict[str, list[dict[str, Any]]]
) -> Path:
    labels_payload = {
        "version": 1,
        "type": "bounding-box-labels",
        "boundingBoxes": bounding_boxes,
    }
    labels_path = output_dir / "bounding_boxes.labels"
    with open(labels_path, "w", encoding="utf-8") as file_handle:
        json.dump(labels_payload, file_handle, indent=2)
    return labels_path


def print_summary(bounding_boxes: dict[str, list[dict[str, Any]]]) -> None:
    total_images = len(bounding_boxes)
    car_boxes = 0
    person_boxes = 0
    car_images = 0
    person_images = 0

    for boxes in bounding_boxes.values():
        labels_in_image = {box["label"] for box in boxes}
        if "car" in labels_in_image:
            car_images += 1
        if "person" in labels_in_image:
            person_images += 1
        for box in boxes:
            if box["label"] == "car":
                car_boxes += 1
            elif box["label"] == "person":
                person_boxes += 1

    print("\n=== Ringkasan Dataset Edge Impulse FOMO ===")
    print(f"Total gambar tersimpan : {total_images}")
    print(f"Gambar berlabel 'car'  : {car_images} ({car_boxes} bounding boxes)")
    print(f"Gambar berlabel 'person': {person_images} ({person_boxes} bounding boxes)")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Siapkan dataset car & person siap upload ke Edge Impulse Studio (FOMO)."
    )
    parser.add_argument(
        "--source",
        choices=("coco", "kaggle"),
        default="coco",
        help="Sumber dataset: 'coco' (default, tanpa API key) atau 'kaggle'.",
    )
    parser.add_argument(
        "--coco-split",
        choices=("val", "train"),
        default="val",
        help="Split COCO 2017 yang dipakai ('val' cepat & cukup untuk ~200 sampel per kelas).",
    )
    parser.add_argument(
        "--kaggle-dataset",
        default="ammarnassanalhajali/pklot-dataset",
        help="Slug dataset Kaggle jika --source kaggle.",
    )
    parser.add_argument(
        "--car-count",
        type=int,
        default=180,
        help="Jumlah target gambar kelas car (default: 180).",
    )
    parser.add_argument(
        "--person-count",
        type=int,
        default=180,
        help="Jumlah target gambar kelas person (default: 180).",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("edge_impulse_dataset"),
        help="Folder output berisi gambar JPG + bounding_boxes.labels.",
    )
    parser.add_argument(
        "--cache-dir",
        type=Path,
        default=Path(".dataset_cache"),
        help="Folder cache sementara untuk file anotasi.",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=42,
        help="Random seed untuk reproducibility.",
    )
    parser.add_argument(
        "--workers",
        type=int,
        default=12,
        help="Jumlah thread unduh paralel untuk COCO.",
    )
    parser.add_argument(
        "--clean",
        action="store_true",
        help="Hapus isi folder output sebelum mulai.",
    )
    parser.add_argument(
        "--strict-clean",
        action="store_true",
        help="Hanya ambil gambar dengan 1-2 objek besar & jelas (>=8%% area) tanpa objek kecil terabaikan.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    if args.clean and args.output_dir.exists():
        shutil.rmtree(args.output_dir)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    args.cache_dir.mkdir(parents=True, exist_ok=True)

    if args.source == "coco":
        bounding_boxes = prepare_from_coco(
            output_dir=args.output_dir,
            cache_dir=args.cache_dir,
            car_target=args.car_count,
            person_target=args.person_count,
            split=args.coco_split,
            seed=args.seed,
            workers=args.workers,
            strict_clean=args.strict_clean,
        )
    else:
        bounding_boxes = prepare_from_kaggle_coco(
            dataset_slug=args.kaggle_dataset,
            output_dir=args.output_dir,
            cache_dir=args.cache_dir,
            car_target=args.car_count,
            person_target=args.person_count,
            seed=args.seed,
        )

    labels_path = write_edge_impulse_labels(args.output_dir, bounding_boxes)
    print_summary(bounding_boxes)
    print(f"\nFile anotasi Edge Impulse tersimpan di: {labels_path.resolve()}")
    print("Upload seluruh isi folder tersebut ke Edge Impulse Studio -> Data acquisition -> Upload data.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
