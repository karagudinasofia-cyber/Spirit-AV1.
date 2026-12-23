import pandas as pd

from model import simulate
from analysis import (
    load_experiment,
    compare,
    plot_graphs,
    RESULTS_DIR
)


def main():

    print("SPIRIT AV-1")

    RESULTS_DIR.mkdir(exist_ok=True)

    flights = []
    comparison = []

    for height in (1000, 3000):

        print(f"Расчёт и обработка: {height} м")

        model = pd.DataFrame(simulate(height))
        experiment = load_experiment(height)

        model.to_csv(
            RESULTS_DIR / f"python_{height}.csv",
            index=False
        )

        flights.append((height, model, experiment))

        comparison.extend(
            compare(height, model, experiment)
        )

    table = pd.DataFrame(comparison)

    table.to_csv(
        RESULTS_DIR / "comparison.csv",
        index=False,
        encoding="utf-8-sig"
    )

    print("\nСРЕДНИЕ ЗНАЧЕНИЯ НА КОНТРОЛЬНОМ УЧАСТКЕ")
    print(table.round(4).to_string(index=False))

    plot_graphs(flights)


if __name__ == "__main__":
    main()
