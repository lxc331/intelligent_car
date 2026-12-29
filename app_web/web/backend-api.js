(function () {
    "use strict";

    function backendOrigin(value) {
        if (!value) return null;
        try {
            const url = new URL(value);
            if (["http:", "https:"].includes(url.protocol) && !url.username && !url.password
                && url.pathname === "/" && !url.search && !url.hash) {
                return url.origin;
            }
        } catch {
            // A bad address in one group must not prevent loading the other.
        }
        console.warn("车辆后端地址需要为 HTTP 或 HTTPS 来源");
        return null;
    }

    const config = window.AppWebConfig;
    const backends = [
        { name: "app_1_2", origin: backendOrigin(config.clawpiBaseUrl), numbers: [1, 2] },
        { name: "app_3_4", origin: backendOrigin(config.legacyBaseUrl), numbers: [3, 4] }
    ];
    let vehicleOrigins = new Map();
    let fleetRequest = 0;

    function endpoint(origin, path, query = {}) {
        if (!origin) throw new Error("车辆后端未配置");
        const url = new URL(path, origin);
        for (const [name, value] of Object.entries(query)) {
            url.searchParams.set(name, value);
        }
        return url.href;
    }

    function read(url, timeout = 5000) {
        return fetch(url, { cache: "no-store", signal: AbortSignal.timeout(timeout) });
    }

    async function readFleet(backend) {
        if (!backend.origin) return null;
        try {
            const response = await read(endpoint(backend.origin, "/api/fleet"), 2500);
            if (!response.ok) return null;
            const fleet = await response.json();
            if (!Array.isArray(fleet?.vehicles)) return null;
            const numbers = new Set();
            for (const vehicle of fleet.vehicles) {
                if (!vehicle || !backend.numbers.includes(vehicle.number) || numbers.has(vehicle.number)
                    || typeof vehicle.id !== "string" || !/^[A-Za-z0-9_.:-]+$/.test(vehicle.id)
                    || vehicle.id === "all") {
                    return null;
                }
                numbers.add(vehicle.number);
            }
            return fleet;
        } catch {
            return null;
        }
    }

    async function loadFleets() {
        const request = ++fleetRequest;
        const fleets = await Promise.all(backends.map(async (backend) => ({
            ...backend,
            snapshot: await readFleet(backend)
        })));
        const counts = new Map();
        for (const { snapshot } of fleets) {
            for (const { id } of snapshot?.vehicles || []) {
                counts.set(id, (counts.get(id) || 0) + 1);
            }
        }
        const owners = new Map();
        for (const { origin, snapshot } of fleets) {
            if (!snapshot) continue;
            snapshot.vehicles = snapshot.vehicles.filter(({ id }) => counts.get(id) === 1);
            for (const { id, number } of snapshot.vehicles) owners.set(id, { origin, number });
        }
        if (request === fleetRequest) vehicleOrigins = owners;
        return fleets;
    }

    function vehicleOrigin(vehicleId) {
        const origin = vehicleOrigins.get(vehicleId)?.origin;
        if (!origin) throw new Error("车辆尚未接入，或所属后端未连接");
        return origin;
    }

    function vehicleUrl(path, vehicleId, query = {}) {
        return endpoint(vehicleOrigin(vehicleId), path, { ...query, vehicle_id: vehicleId });
    }

    async function getVehicle(path, vehicleId, query) {
        return read(vehicleUrl(path, vehicleId, query));
    }

    async function postVehicle(path, vehicleId, fields = {}, { keepalive = false } = {}) {
        return fetch(endpoint(vehicleOrigin(vehicleId), path), {
            method: "POST",
            // Stop requests can be sent during page exit without waiting for a preflight.
            headers: { "Content-Type": keepalive ? "text/plain;charset=UTF-8" : "application/json" },
            body: JSON.stringify({ ...fields, vehicle_id: vehicleId }),
            keepalive
        });
    }

    async function getSandbox(path) {
        return read(endpoint(backends[0].origin, path));
    }

    async function loadFleetPoses(onUpdate) {
        await Promise.all(backends.map(async ({ name, origin, numbers }) => {
            const start = performance.now();
            let snapshot = null;
            if (origin && Array.from(vehicleOrigins.values()).some((owner) =>
                owner.origin === origin && numbers.includes(owner.number))) {
                try {
                    const response = await read(endpoint(origin, "/api/fleet/poses"), 1000);
                    if (response.ok) {
                        const data = await response.json();
                        if (Array.isArray(data.vehicles)) {
                            const counts = new Map();
                            for (const pose of data.vehicles) {
                                if (pose) counts.set(pose.vehicle_id, (counts.get(pose.vehicle_id) || 0) + 1);
                            }
                            const vehicles = data.vehicles.flatMap((pose) => {
                                const owner = vehicleOrigins.get(pose?.vehicle_id);
                                return owner?.origin === origin && numbers.includes(owner.number)
                                    && counts.get(pose.vehicle_id) === 1
                                    ? [{ ...pose, number: owner.number }] : [];
                            });
                            snapshot = { ...data, vehicles };
                        }
                    }
                } catch {
                    // Each backend loses only its own markers.
                }
            }
            onUpdate(name, snapshot, performance.now() - start);
        }));
    }

    async function startFleetCruise(requestId, speed) {
        return fetch(endpoint(backends[0].origin, "/api/fleet/cruise/start"), {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ request_id: requestId, speed }),
            signal: AbortSignal.timeout(6000)
        });
    }

    async function stopFleetCruise() {
        return fetch(endpoint(backends[0].origin, "/api/fleet/cruise/stop"), {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: "{}",
            signal: AbortSignal.timeout(6000)
        });
    }

    async function getFleetCruiseState() {
        return read(endpoint(backends[0].origin, "/api/fleet/cruise/state"), 2500);
    }

    async function shutdownVehicle(vehicleId) {
        return fetch(endpoint(vehicleOrigin(vehicleId), "/api/vehicle/shutdown"), {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ vehicle_id: vehicleId }),
            signal: AbortSignal.timeout(25000)
        });
    }

    window.AppWebApi = Object.freeze({
        loadFleets, loadFleetPoses, vehicleUrl, getVehicle, postVehicle, getSandbox,
        startFleetCruise, stopFleetCruise, getFleetCruiseState, shutdownVehicle
    });
})();
