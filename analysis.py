from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

ROOT = Path(__file__).parent
DATA_DIR = ROOT / "data"
RESULTS_DIR = ROOT / "results"
GRAPHS_DIR = ROOT / "graphs"


def load_experiment(height):

    file = next(DATA_DIR.glob(f"B2_auto_2_{height}m_*.csv"))

    data = pd.read_csv(file)

    t = data["elapsed_s"].to_numpy()
    v = data["speed_surface_m_s"].to_numpy()

    if not np.all(np.diff(t) > 0):
        raise ValueError("Нарушен порядок времени в CSV")

    data["acceleration"] = np.gradient(v, t)

    return data


def compare(height, model, experiment):

    p = model[model["phase"] == "cruise"]
    k = experiment[experiment["phase"] == "cruise"]

    rows = []

    for name, p_col, k_col, unit in (
        ("Высота", "altitude", "mean_altitude_m", "м"),
        ("Скорость", "speed", "speed_surface_m_s", "м/с"),
        ("Ускорение", "acceleration", "acceleration", "м/с²")
    ):

        p_mean = p[p_col].mean()
        k_mean = k[k_col].mean()

        rows.append({
            "Высота задания, м": height,
            "Величина": name,
            "Единица": unit,
            "Python": p_mean,
            "KSP": k_mean,
            "Разность Python - KSP": p_mean - k_mean
        })

    return rows


def plot_graphs(flights):

    GRAPHS_DIR.mkdir(exist_ok=True)

    for filename, model_col, ksp_col, label in (
        ("speed.png", "speed",
         "speed_surface_m_s", "Скорость, м/с"),

        ("altitude.png", "altitude",
         "mean_altitude_m", "Высота над уровнем моря, м"),

        ("acceleration.png", "acceleration",
         "acceleration", "Ускорение dV/dt, м/с²")
    ):

        fig, axes = plt.subplots(
            1, 2, figsize=(12, 4.8)
        )

        for ax, (height, model, experiment) in zip(
                axes, flights):

            ax.plot(
                model["time"],
                model[model_col],
                label="Python",
                linewidth=1.6
            )

            ax.plot(
                experiment["elapsed_s"],
                experiment[ksp_col],
                label="KSP",
                linewidth=1.1
            )

            ax.set_title(f"Заданная высота {height} м")
            ax.set_xlabel("Время от начала записи или расчёта, с")
            ax.set_ylabel(label)
            ax.grid(alpha=0.25)
            ax.legend()

        fig.tight_layout()

        fig.savefig(
            GRAPHS_DIR / filename,
            dpi=300
        )

        plt.close(fig)

        print("Создан график:", filename)
