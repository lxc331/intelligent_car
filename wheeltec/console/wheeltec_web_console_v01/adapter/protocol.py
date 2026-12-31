"""Vehicle-agnostic adapter protocol for future unified upper-computer integration.

Any vehicle vendor adapter (WHEELTEC, ClawPi, or simulation fleets) can implement
this protocol so the Generic Business API (api/) and Web Frontend (web/) remain
completely decoupled from vehicle-specific ROS topics, SSH transport, or chassis
kinematics.
"""
from __future__ import annotations

from typing import Any, Callable, Protocol


class VehicleAdapter(Protocol):
    """Contract between the Generic Business API and a vehicle-specific backend."""

    adapter_name: str

    def set_event_callback(self, callback: Callable[[str, dict[str, Any]], None] | None) -> None:
        """Register callback invoked on telemetry/log updates: callback(event_type, payload)."""
        ...

    def list_vehicles(self) -> list[dict[str, Any]]:
        """Return summary descriptors for all configured vehicles."""
        ...

    def get_vehicle_snapshot(self, vehicle_id: str) -> dict[str, Any]:
        """Return an atomic fail-closed snapshot for one vehicle."""
        ...

    def get_all_snapshots(self) -> dict[str, dict[str, Any]]:
        """Return atomic snapshots keyed by vehicle_id."""
        ...

    def get_map_bundle(self) -> dict[str, Any]:
        """Return map metadata, bounds, layers, road graph, and preview routes."""
        ...

    def get_map_layer_png(self, layer_name: str) -> bytes:
        """Return raw PNG bytes for a named map layer ('map', 'roads', 'keepout')."""
        ...

    def plan_route(self, payload: dict[str, Any]) -> dict[str, Any]:
        ...

    def get_traffic_signal_snapshot(self) -> dict[str, Any]:
        """Return passive UDP 8765 / simulated traffic-signal snapshot with fail-closed gate."""
        ...

    def configure_traffic_signal(self, action: str, params: dict[str, Any]) -> dict[str, Any]:
        """Switch passive traffic-signal observer mode ('offline', 'sim_cycle', 'sim_stale', 'sim_unknown', 'udp_passive')."""
        ...

    def build_unified_fleet_snapshot(self) -> dict[str, Any]:
        """Return model-agnostic unified fleet snapshot aligned with upstream dashboard."""
        ...

    def configure_source(self, vehicle_id: str, action: str, params: dict[str, Any]) -> dict[str, Any]:
        """Switch data source / mock scenario / offline replay transport for one vehicle."""
        ...

    def plan_ssh_connection(self, vehicle_id: str, request: dict[str, Any]) -> dict[str, Any]:
        """Offline-only SSH Direct / ProxyJump plan & strict host-key pin verification."""
        ...

    def get_control_contract(self, vehicle_id: str) -> dict[str, Any]:
        """Return reserved Teleop / Gamepad / Nav2 Action interface contracts & lock status."""
        ...

    def control_vehicle(self, vehicle_id: str, command: str, payload: dict[str, Any]) -> dict[str, Any]:
        ...

    def get_control_state(self, vehicle_id: str) -> dict[str, Any]:
        ...

    def validate_teleop_dry_run(self, vehicle_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        """Validate a manual teleop command schema without enabling real motion."""
        ...

    def validate_stop_dry_run(self, vehicle_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        """Validate a software stop request schema without claiming physical stop."""
        ...

    def validate_gamepad_preview(self, vehicle_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        """Validate/normalize browser Gamepad input preview without enabling real motion."""
        ...

    def validate_nav2_goal_dry_run(self, vehicle_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        """Validate a reserved Nav2 NavigateToPose Action goal without dispatching."""
        ...

    def validate_nav2_cancel_dry_run(self, vehicle_id: str, payload: dict[str, Any]) -> dict[str, Any]:
        """Validate a reserved Nav2 CancelGoal request without dispatching."""
        ...

    def shutdown(self) -> None:
        """Cleanly terminate any local subprocess streams and release resources."""
        ...
