"""Readiness response for the four-vehicle cruise entry point."""


def start_fleet_cruise(repository, request_id):
    """Reject the whole start request until both cruise backends are integrated."""
    vehicles = {item["number"]: item for item in repository.snapshot()["vehicles"]}
    results = []
    for number in range(1, 5):
        vehicle = vehicles.get(number)
        if number > 2:
            reason = "旧车巡航后端待接入"
        elif vehicle is None:
            reason = "车辆档案待配置"
        else:
            reason = "ClawPi 巡航任务待接入"
        results.append({
            "number": number,
            "vehicle_id": vehicle["id"] if vehicle else None,
            "ready": False,
            "started": False,
            "reason": reason,
        })
    return {
        "ok": False,
        "state": "blocked",
        "request_id": request_id,
        "reason": "四车巡航未启动",
        "vehicles": results,
    }
