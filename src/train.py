"""
PayirBot 2.0 - Training Script
Runs two-stage MobileNetV2 transfer learning:
    Stage 1: train the new head only (base frozen)
    Stage 2: fine-tune the top layers of the base at a low learning rate

Saves:
    - Best checkpoint during training -> models/checkpoints/
    - Final trained model            -> models/final_model.h5
    - Training curves (accuracy/loss)-> results/training_history.png

Run:
    python src/train.py
"""

import argparse
import os

# Project root can differ from current working directory when the script is
# invoked from another location. Use the script's parent directory.
PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# macOS sandbox and multiprocessing can cause TF/Matplotlib crashes if default
# cache/config dirs are not writable. Use local writable project directories.
os.environ["MPLCONFIGDIR"] = os.path.join(PROJECT_ROOT, ".mplconfig")
os.makedirs(os.environ["MPLCONFIGDIR"], exist_ok=True)
os.environ["KERAS_HOME"] = os.path.join(PROJECT_ROOT, ".keras")
os.makedirs(os.environ["KERAS_HOME"], exist_ok=True)
os.environ["TF_CPP_MIN_LOG_LEVEL"] = "2"
os.environ["TF_NUM_INTEROP_THREADS"] = "1"
os.environ["TF_NUM_INTRAOP_THREADS"] = "1"
os.environ["TF_DETERMINISTIC_OPS"] = "1"
os.environ["TF_FORCE_GPU_ALLOW_GROWTH"] = "true"
os.environ["OMP_NUM_THREADS"] = "1"
os.environ["MKL_NUM_THREADS"] = "1"

import matplotlib.pyplot as plt
import tensorflow as tf

# Set a deterministic random seed so dropout and augmented ops behave
# properly under TF_DETERMINISTIC_OPS.
tf.random.set_seed(123)

from config import (
    STAGE1_EPOCHS,
    STAGE1_LEARNING_RATE,
    STAGE2_EPOCHS,
    STAGE2_LEARNING_RATE,
    FINE_TUNE_AT_LAYER,
    CHECKPOINTS_DIR,
    FINAL_MODEL_PATH,
    RESULTS_DIR,
    TRAIN_DIR,
    LABEL_SMOOTHING,
    REALWORLD_SAMPLE_FRACTION,
)
from class_balance import compute_class_weights
from data_loader import get_datasets, get_training_datasets, get_realworld_test_dataset
from build_model import build_model, set_fine_tune_layers


class RealWorldAccuracy(tf.keras.callbacks.Callback):
    """
    Adds `val_real_accuracy` (PlantDoc crops of val/ only) to the epoch logs.
    Must come before ModelCheckpoint/EarlyStopping in the callback list so they
    can monitor it.
    """

    def __init__(self, dataset):
        super().__init__()
        self.dataset = dataset

    def on_epoch_end(self, epoch, logs=None):
        _, accuracy = self.model.evaluate(self.dataset, verbose=0)
        if logs is not None:
            logs["val_real_accuracy"] = accuracy
        print(f"  val_real_accuracy (PlantDoc field photos): {accuracy:.4f}")


def get_callbacks(checkpoint_name, val_realworld_ds):
    """Checkpointing + early stopping, reused for both training stages."""
    os.makedirs(CHECKPOINTS_DIR, exist_ok=True)
    checkpoint_path = os.path.join(CHECKPOINTS_DIR, checkpoint_name)

    # Pick the model that does best on field photos when we have them: overall
    # val accuracy is ~90% lab images and hides real-world regressions.
    monitor = "val_accuracy"
    callbacks = []
    if val_realworld_ds is not None:
        callbacks.append(RealWorldAccuracy(val_realworld_ds))
        monitor = "val_real_accuracy"

    return callbacks + [
        tf.keras.callbacks.ModelCheckpoint(
            checkpoint_path,
            monitor=monitor,
            mode="max",
            save_best_only=True,
            save_weights_only=False,
            verbose=1,
        ),
        tf.keras.callbacks.EarlyStopping(
            monitor=monitor,
            mode="max",
            patience=4,
            restore_best_weights=True,
            verbose=1,
        ),
        tf.keras.callbacks.ReduceLROnPlateau(
            monitor="val_loss",
            factor=0.5,
            patience=2,
            verbose=1,
        ),
    ]


def merge_histories(hist1, hist2):
    """Combine Stage 1 + Stage 2 keras History objects into one dict."""
    merged = {}
    for key in hist1.history:
        merged[key] = hist1.history[key] + hist2.history.get(key, [])
    return merged


def plot_history(history_dict):
    """Save accuracy/loss curves to results/training_history.png."""
    os.makedirs(RESULTS_DIR, exist_ok=True)

    fig, axes = plt.subplots(1, 2, figsize=(12, 5))

    axes[0].plot(history_dict["accuracy"], label="Train Accuracy")
    axes[0].plot(history_dict["val_accuracy"], label="Val Accuracy")
    if "val_real_accuracy" in history_dict:
        axes[0].plot(history_dict["val_real_accuracy"], label="Val Accuracy (field photos)")
    axes[0].set_title("Accuracy over Epochs")
    axes[0].set_xlabel("Epoch")
    axes[0].set_ylabel("Accuracy")
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(history_dict["loss"], label="Train Loss")
    axes[1].plot(history_dict["val_loss"], label="Val Loss")
    axes[1].set_title("Loss over Epochs")
    axes[1].set_xlabel("Epoch")
    axes[1].set_ylabel("Loss")
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)

    plt.tight_layout()
    out_path = os.path.join(RESULTS_DIR, "training_history.png")
    plt.savefig(out_path, dpi=150)
    print(f"Saved training curves to {out_path}")


def parse_args():
    parser = argparse.ArgumentParser(
        description="Train the PayirBot MobileNetV2 disease classifier."
    )
    parser.add_argument(
        "--stage1-epochs",
        type=int,
        default=STAGE1_EPOCHS,
        help="Number of epochs for stage 1 head training",
    )
    parser.add_argument(
        "--stage2-epochs",
        type=int,
        default=STAGE2_EPOCHS,
        help="Number of epochs for stage 2 fine-tuning",
    )
    parser.add_argument(
        "--fine-tune-at",
        type=int,
        default=FINE_TUNE_AT_LAYER,
        help="Layer index to start fine-tuning from",
    )
    parser.add_argument(
        "--disable-stage2",
        action="store_true",
        help="Skip stage 2 fine-tuning",
    )
    parser.add_argument(
        "--realworld-fraction",
        type=float,
        default=REALWORLD_SAMPLE_FRACTION,
        help="Share of each training batch drawn from PlantDoc field photos (0 = natural mix)",
    )
    parser.add_argument(
        "--steps-per-epoch",
        type=int,
        default=None,
        help="Override batches per epoch (for quick smoke tests)",
    )
    parser.add_argument(
        "--validation-steps",
        type=int,
        default=None,
        help="Limit validation batches per epoch (for quick smoke tests)",
    )
    return parser.parse_args()


def main(args):
    print("Loading datasets...")
    train_ds, steps_per_epoch, val_ds, val_realworld_ds, class_names = get_training_datasets(
        args.realworld_fraction
    )
    _, _, test_ds, _ = get_datasets()
    if args.steps_per_epoch:
        steps_per_epoch = args.steps_per_epoch
    print(f"Loaded {len(class_names)} classes, {steps_per_epoch} steps per epoch.\n")

    loss = tf.keras.losses.CategoricalCrossentropy(label_smoothing=LABEL_SMOOTHING)
    fit_kwargs = dict(
        steps_per_epoch=steps_per_epoch,
        validation_steps=args.validation_steps,
    )

    # Small classes (e.g. rice, sugarcane) count more so they are not ignored
    class_weights = compute_class_weights(TRAIN_DIR, class_names)

    print("Building model...")
    model, base_model = build_model()

    # ── Stage 1: train the new head, base frozen ──
    print("\n" + "=" * 50)
    print("STAGE 1: Training classification head (base frozen)")
    print("=" * 50)

    model.compile(
        optimizer=tf.keras.optimizers.Adam(learning_rate=STAGE1_LEARNING_RATE),
        loss=loss,
        metrics=["accuracy"],
    )

    history_stage1 = model.fit(
        train_ds,
        validation_data=val_ds,
        epochs=args.stage1_epochs,
        callbacks=get_callbacks("stage1_best.h5", val_realworld_ds),
        class_weight=class_weights,
        **fit_kwargs,
    )

    # ── Stage 2: unfreeze top layers, fine-tune at low LR ──
    if not args.disable_stage2 and args.stage2_epochs > 0:
        print("\n" + "=" * 50)
        print(f"STAGE 2: Fine-tuning from layer {args.fine_tune_at} onward")
        print("=" * 50)

        set_fine_tune_layers(base_model, args.fine_tune_at)

        model.compile(
            optimizer=tf.keras.optimizers.Adam(learning_rate=STAGE2_LEARNING_RATE),
            loss=loss,
            metrics=["accuracy"],
        )

        history_stage2 = model.fit(
            train_ds,
            validation_data=val_ds,
            epochs=args.stage2_epochs,
            callbacks=get_callbacks("stage2_best.h5", val_realworld_ds),
            class_weight=class_weights,
            **fit_kwargs,
        )

        merged_history = merge_histories(history_stage1, history_stage2)
    else:
        print("\nStage 2 fine-tuning skipped.")
        merged_history = history_stage1.history

    # ── Save final model + training curves ──
    os.makedirs(os.path.dirname(FINAL_MODEL_PATH), exist_ok=True)
    model.save(FINAL_MODEL_PATH)
    print(f"\nFinal model saved to {FINAL_MODEL_PATH}")

    plot_history(merged_history)

    # ── Quick test set evaluation ──
    print("\nEvaluating on held-out test set...")
    test_loss, test_acc = model.evaluate(test_ds)
    print(f"Test accuracy: {test_acc:.4f}")
    print(f"Test loss: {test_loss:.4f}")

    realworld_test_ds = get_realworld_test_dataset()
    if realworld_test_ds is not None:
        _, real_acc = model.evaluate(realworld_test_ds, verbose=0)
        print(f"Test accuracy on PlantDoc field photos: {real_acc:.4f}")
    print("\nFor detailed metrics (precision/recall/F1/confusion matrix), run: python src/evaluate.py")


if __name__ == "__main__":
    args = parse_args()
    main(args)