"""
PayirBot 2.0 - Database Layer
Handles all SQLite storage for inspection records.

Used by dashboard.py - not meant to be run directly.
"""

import sqlite3
import os
from datetime import datetime

from config import PROJECT_ROOT

# PAYIRBOT_DATA_DIR points the dashboard at another data folder, e.g. the
# mock robot's results: PAYIRBOT_DATA_DIR=dashboard_data/mock
DATA_DIR = os.environ.get("PAYIRBOT_DATA_DIR") or os.path.join(PROJECT_ROOT, "dashboard_data")
DB_PATH = os.path.join(DATA_DIR, "payirbot.db")
IMAGES_DIR = os.path.join(DATA_DIR, "captured_images")


def init_db(db_path=None, images_dir=None):
    """Create the database and inspections table if they don't exist yet."""
    db_path = db_path or DB_PATH
    os.makedirs(os.path.dirname(db_path), exist_ok=True)
    os.makedirs(images_dir or IMAGES_DIR, exist_ok=True)

    conn = sqlite3.connect(db_path)
    cursor = conn.cursor()
    cursor.execute("""
        CREATE TABLE IF NOT EXISTS inspections (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            plant_number INTEGER,
            disease TEXT,
            confidence REAL,
            image_path TEXT,
            timestamp TEXT
        )
    """)
    columns = [row[1] for row in cursor.execute("PRAGMA table_info(inspections)")]
    if "image_hash" not in columns:   # older databases: add the photo fingerprint column
        cursor.execute("ALTER TABLE inspections ADD COLUMN image_hash TEXT")
    conn.commit()
    conn.close()


def get_next_plant_number(db_path=None):
    """Returns the next sequential plant number for a new inspection."""
    conn = sqlite3.connect(db_path or DB_PATH)
    cursor = conn.cursor()
    cursor.execute("SELECT MAX(plant_number) FROM inspections")
    result = cursor.fetchone()[0]
    conn.close()
    return (result or 0) + 1


def save_inspection(plant_number, disease, confidence, image_path, db_path=None):
    """Insert a new inspection record into the database."""
    conn = sqlite3.connect(db_path or DB_PATH)
    cursor = conn.cursor()
    cursor.execute("""
        INSERT INTO inspections (plant_number, disease, confidence, image_path, timestamp)
        VALUES (?, ?, ?, ?, ?)
    """, (
        plant_number,
        disease,
        confidence,
        image_path,
        datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
    ))
    conn.commit()
    conn.close()


def get_all_inspections():
    """Returns all inspection records, most recent first."""
    conn = sqlite3.connect(DB_PATH)
    cursor = conn.cursor()
    cursor.execute("""
        SELECT plant_number, disease, confidence, image_path, timestamp
        FROM inspections
        ORDER BY id DESC
    """)
    rows = cursor.fetchall()
    conn.close()
    return rows


def get_summary_stats(db_path=None):
    """Returns (total_count, healthy_count, diseased_count) for the dashboard header."""
    conn = sqlite3.connect(db_path or DB_PATH)
    cursor = conn.cursor()
    cursor.execute("SELECT COUNT(*) FROM inspections")
    total = cursor.fetchone()[0]
    cursor.execute("SELECT COUNT(*) FROM inspections WHERE disease LIKE '%healthy%'")
    healthy = cursor.fetchone()[0]
    conn.close()
    diseased = total - healthy
    return total, healthy, diseased


def get_disease_inspections(db_path=None):
    """Returns only the diseased (not healthy) inspections, most recent first."""
    conn = sqlite3.connect(db_path or DB_PATH)
    cursor = conn.cursor()
    cursor.execute("""
        SELECT plant_number, disease, confidence, image_path, timestamp
        FROM inspections
        WHERE disease NOT LIKE '%healthy%'
        ORDER BY id DESC
    """)
    rows = cursor.fetchall()
    conn.close()
    return rows


def set_image_hash(plant_number, image_hash, db_path=None):
    """Store the photo fingerprint (leaf_check.image_hash) of an inspection."""
    conn = sqlite3.connect(db_path or DB_PATH)
    conn.execute("UPDATE inspections SET image_hash = ? WHERE plant_number = ?", (image_hash, plant_number))
    conn.commit()
    conn.close()


def find_same_photo(image_hash, max_bits, db_path=None):
    """
    The earlier inspection whose photo is (nearly) the same as this one:
    (plant_number, disease, confidence, image_path, timestamp), or None.
    Inspections saved before fingerprints existed get theirs from their photo file.
    """
    from PIL import Image

    import leaf_check

    conn = sqlite3.connect(db_path or DB_PATH)
    try:
        rows = conn.execute("""
            SELECT id, plant_number, disease, confidence, image_path, timestamp, image_hash
            FROM inspections ORDER BY id DESC
        """).fetchall()
        best = None
        for row_id, plant_number, disease, confidence, image_path, timestamp, stored in rows:
            if stored is None:
                try:
                    with Image.open(image_path) as photo:
                        stored = leaf_check.image_hash(photo)
                except OSError:
                    stored = ""          # photo missing: never matches, never retried
                conn.execute("UPDATE inspections SET image_hash = ? WHERE id = ?", (stored, row_id))
            if not stored:
                continue
            bits = leaf_check.hash_distance(image_hash, stored)
            if bits <= max_bits and (best is None or bits < best[0]):
                best = (bits, (plant_number, disease, confidence, image_path, timestamp))
        conn.commit()
        return best[1] if best else None
    finally:
        conn.close()
