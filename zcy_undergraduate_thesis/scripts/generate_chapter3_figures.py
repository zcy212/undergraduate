from pathlib import Path

import matplotlib
import numpy as np
from matplotlib.font_manager import FontProperties

matplotlib.use("Agg")
import matplotlib.pyplot as plt


ROOT = Path(__file__).resolve().parents[1]
IMAGE_DIR = ROOT / "images"
FONT_PATH = ROOT / "STXIHEI.TTF"


def main() -> None:
    IMAGE_DIR.mkdir(exist_ok=True)
    chinese_font = FontProperties(fname=str(FONT_PATH)) if FONT_PATH.exists() else None

    rho = np.linspace(0.05, 6.0, 300)

    fig, ax = plt.subplots(figsize=(5.8, 3.8), constrained_layout=True)

    gain = 1.0 / (1.0 + rho)
    ax.plot(rho, gain, linewidth=2.4, color="#1f77b4")
    ax.axvline(1.0, color="0.55", linewidth=1.0, linestyle="-.")
    ax.axhline(0.5, color="0.55", linewidth=1.0, linestyle="-.")
    ax.scatter([1.0], [0.5], s=24, color="black", zorder=5)
    ax.set_xlim(0.0, 6.0)
    ax.set_ylim(0.0, 1.0)
    ax.set_xlabel(r"$\rho=\beta/\alpha$")
    ax.set_ylabel(r"$g(\rho)=1/(1+\rho)$")
    ax.grid(True, linewidth=0.5, alpha=0.35)

    fig.savefig(IMAGE_DIR / "chapter3_relative_gain.pdf", bbox_inches="tight")
    fig.savefig(IMAGE_DIR / "chapter3_relative_gain.png", dpi=220, bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    main()
