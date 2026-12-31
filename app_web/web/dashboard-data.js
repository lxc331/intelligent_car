(function () {
    "use strict";

    const { features: catalog, pageRoutes } = window.AppWebCatalog;
    const clockFormat = new Intl.DateTimeFormat("zh-CN", {
        hour: "2-digit", minute: "2-digit", second: "2-digit", hourCycle: "h23"
    });

    function selectVehicle(vehicles, byId, requestedId, defaultId, onlineCount) {
        if (requestedId === "all") {
            return {
                id: "all",
                name: "全部车辆",
                transport: "mixed",
                transport_label: "多车视图",
                endpoint: `${vehicles.length} 台配置车辆`,
                online: onlineCount > 0,
                ros_label: `${vehicles.filter((item) => item.ros_reachable === true).length} 路可达`,
                camera_label: `${vehicles.filter((item) => item.camera_reachable === true).length} 路可达`
            };
        }
        return byId.get(requestedId) || byId.get(defaultId) || vehicles[0] || {
            id: "",
            name: "等待车辆数据",
            ros_label: "未连接",
            camera_label: "未连接"
        };
    }

    async function load(requestedId) {
        const fleets = await window.AppWebApi.loadFleets();
        const snapshots = fleets.flatMap(({ snapshot }) => snapshot ? [snapshot] : []);
        // 1、2 号车与 3、4 号车后端对等直连：取第一份在线快照作为默认选择与系统信息基准，
        // 任意一组离线时另一组仍可正常展示车辆档案。
        const primary = snapshots[0] || null;
        const vehicles = snapshots.flatMap(({ vehicles }) => vehicles)
            .map((vehicle) => ({
                ...vehicle,
                name: typeof vehicle.name === "string" ? vehicle.name.replace(/（车贴[12]号）$/, "") : vehicle.name
            }))
            .sort((a, b) => a.number - b.number);
        const byId = new Map(vehicles.map((vehicle) => [vehicle.id, vehicle]));
        const byNumber = new Map(vehicles.map((vehicle) => [vehicle.number, vehicle]));
        const onlineCount = vehicles.filter((vehicle) => vehicle.online).length;
        const vehicle = selectVehicle(vehicles, byId, requestedId, primary?.selected_vehicle_id, onlineCount);
        const mapCount = primary?.system?.map_count ?? 0;
        const features = catalog.map((feature) => ({
            ...feature,
            capability_count: feature.capabilities.length,
            status: vehicle.online ? "链路可达" : "入口就绪"
        }));
        const now = new Date();
        return {
            generated_at: now.toISOString(),
            generated_at_label: clockFormat.format(now),
            source: { label: "车辆后端与端口探测", mode: "read-only" },
            selected_vehicle_id: vehicle.id,
            vehicle,
            vehicles,
            fleet_slots: Array.from({ length: 4 }, (_, index) => ({
                number: index + 1,
                name: `${index + 1} 号车`,
                vehicle_id: byNumber.get(index + 1)?.id ?? null
            })),
            backends: Object.fromEntries(fleets.map(({ name, origin, snapshot }) => [
                name, snapshot ? "ready" : origin ? "unreachable" : "unconfigured"
            ])),
            features,
            page_routes: pageRoutes.map((page) => ({
                ...page, implementation: "placeholder", status_label: "接口已保留"
            })),
            system: {
                feature_count: features.length,
                capability_count: features.reduce((total, feature) => total + feature.capability_count, 0),
                page_count: pageRoutes.length,
                vehicle_count: vehicles.length,
                online_count: onlineCount,
                online_rate: vehicles.length ? Math.round(100 * onlineCount / vehicles.length) : 0,
                map_count: mapCount,
                map_readiness: Math.min(100, mapCount * 20),
                config_ok: Boolean(primary) && snapshots.every(({ system }) => system?.config_ok !== false)
            },
            control: Object.fromEntries(snapshots.flatMap(({ control }) => Object.entries(control || {}))
                .filter(([id]) => byId.has(id))),
            safety: { mode: "只读监控", chassis: "未占用", traffic: "等待联动", motion_ready: false },
            events: snapshots.flatMap(({ events }) => events || [])
        };
    }

    window.AppWebDashboard = Object.freeze({ load });
})();
