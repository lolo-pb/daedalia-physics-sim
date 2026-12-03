"""Entry point for policies that set the base throttle before PID correction."""

from training.train_altitude import main


if __name__ == "__main__":
    main(controller="base-throttle", default_output_dir="outputs/training/base-throttle")
