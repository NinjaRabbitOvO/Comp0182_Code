import importlib

m = importlib.import_module("04_search_budget")


def main():
    tests = [
        ("B01", "C01", m.CASES[0][2], 10000),
        ("B03", "C02", 0.501, 1000),
    ]

    print("===== M7.4 SMOKE TEST =====")

    for case_id, scenario, distance, budget in tests:
        result = m.run_case(scenario, distance, budget)

        print(
            case_id,
            "status =", result["status"],
            "SOC =", result.get("soc"),
            "A* =", result.get("astar_calls"),
            "runtime_ms =", result.get("planning_ms"),
        )

        assert result["status"] == "SOLVED", result
        assert result["safe"] is True

    print("M7.4 SMOKE TEST: PASS")


if __name__ == "__main__":
    main()
