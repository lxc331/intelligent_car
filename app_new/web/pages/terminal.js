(function () {
    "use strict";

    let activeVehicleId = "";
    let fileController = null;
    let cleanupPage = null;

    function escapeHtml(value) {
        return String(value ?? "")
            .replaceAll("&", "&amp;")
            .replaceAll("<", "&lt;")
            .replaceAll(">", "&gt;")
            .replaceAll('"', "&quot;")
            .replaceAll("'", "&#039;");
    }

    function vehicleOptions(vehicles, selected) {
        return vehicles.map((vehicle) => `
            <option value="${vehicle.id}"${vehicle.id === selected ? " selected" : ""}>${vehicle.name} · ${vehicle.id}</option>
        `).join("");
    }

    function mount(host, page, dashboard) {
        const vehicles = dashboard?.vehicles || [];
        let vehicleId = dashboard?.selected_vehicle_id;
        if (!vehicles.some((vehicle) => vehicle.id === vehicleId)) {
            vehicleId = vehicles[0]?.id || "";
        }
        activeVehicleId = vehicleId;

        host.innerHTML = `
            <div class="terminal-page">
                <div class="terminal-connection-bar">
                    <select data-terminal-vehicle aria-label="终端车辆">${vehicleOptions(vehicles, vehicleId)}</select>
                    <input data-terminal-user value="pi" placeholder="SSH 用户名" autocomplete="username">
                    <input data-terminal-password type="password" placeholder="SSH 密码" autocomplete="current-password">
                    <input data-terminal-port type="number" min="1" max="65535" value="22" aria-label="SSH 端口">
                    <button type="button" class="primary" data-terminal-connect>连接 SSH</button>
                    <button type="button" class="danger" data-terminal-disconnect>断开</button>
                    <span class="terminal-ssh-status" data-terminal-status><i></i><span>SSH 未连接</span></span>
                </div>
                <div class="terminal-shell">
                    <div class="terminal-action-bar">
                        <button type="button" data-terminal-control="ctrl-c">Ctrl+C 中断</button>
                        <button type="button" data-terminal-control="clear">清屏</button>
                        <button type="button" data-terminal-control="container">进入 ClawPi</button>
                        <button type="button" data-terminal-control="copy">复制</button>
                        <button type="button" data-terminal-control="paste">粘贴</button>
                        <span>远端 Linux PTY · xterm-256color</span>
                    </div>
                    <div class="terminal-xterm-host" data-terminal-screen></div>
                </div>
            </div>
        `;

        const vehicleSelect = host.querySelector("[data-terminal-vehicle]");
        const userInput = host.querySelector("[data-terminal-user]");
        const passwordInput = host.querySelector("[data-terminal-password]");
        const portInput = host.querySelector("[data-terminal-port]");
        const connectButton = host.querySelector("[data-terminal-connect]");
        const disconnectButton = host.querySelector("[data-terminal-disconnect]");
        const status = host.querySelector("[data-terminal-status]");
        const actionButtons = [...host.querySelectorAll("[data-terminal-control]")];
        const screen = host.querySelector("[data-terminal-screen]");

        if (!window.Terminal || !window.FitAddon?.FitAddon) {
            screen.textContent = "xterm.js 本地资源加载失败";
            return;
        }

        const terminal = new window.Terminal({
            cursorBlink: true,
            convertEol: false,
            fontFamily: '"Cascadia Mono", "Consolas", monospace',
            fontSize: 13,
            scrollback: 1200,
            theme: {
                background: "#050a10",
                foreground: "#d6e4f0",
                cursor: "#39c8ff",
                selectionBackground: "#1d648e88"
            }
        });
        const fitAddon = new window.FitAddon.FitAddon();
        terminal.loadAddon(fitAddon);
        terminal.open(screen);

        let eventSource = null;
        let connected = false;
        let disposed = false;
        let pendingResize = null;
        let latestState = null;

        function setStatus(text, online = false) {
            status.classList.toggle("online", online);
            status.querySelector("span").textContent = text;
        }

        function applyState(state) {
            latestState = state;
            connected = Boolean(state?.connected);
            setStatus(connected ? "SSH 已连接" : (state?.phase || "SSH 未连接"), connected);
            connectButton.disabled = connected || state?.phase === "SSH 连接中";
            disconnectButton.disabled = !connected && state?.phase !== "SSH 连接中";
            actionButtons.forEach((button) => {
                if (button.dataset.terminalControl !== "copy") {
                    button.disabled = !connected;
                }
            });
            if (state?.username) userInput.value = state.username;
            if (state?.port) portInput.value = state.port;
            passwordInput.placeholder = state?.password_available
                ? "已读取本机密码（留空复用）"
                : "SSH 密码";
        }

        async function post(path, payload) {
            const response = await fetch(`/api/terminal/${path}`, {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify({ vehicle_id: vehicleId, ...payload })
            });
            const result = await response.json().catch(() => ({}));
            if (result.state) applyState(result.state);
            if (!response.ok || result.ok === false) {
                throw new Error(result.reason || `HTTP ${response.status}`);
            }
            return result;
        }

        async function refreshState() {
            try {
                const response = await fetch(
                    `/api/terminal/state?vehicle_id=${encodeURIComponent(vehicleId)}`,
                    { cache: "no-store" }
                );
                if (response.ok) applyState(await response.json());
            } catch {
                setStatus("终端服务不可用", false);
            }
        }

        function openEvents() {
            if (eventSource) eventSource.close();
            eventSource = new EventSource(
                `/api/terminal/events?vehicle_id=${encodeURIComponent(vehicleId)}`
            );
            eventSource.onmessage = (message) => {
                let event;
                try {
                    event = JSON.parse(message.data);
                } catch {
                    return;
                }
                if (event.kind === "history") {
                    terminal.reset();
                    terminal.write(event.data || "");
                } else if (event.kind === "reset") {
                    terminal.clear();
                } else if (event.kind === "data") {
                    terminal.write(event.data || "");
                } else if (event.kind === "notice") {
                    terminal.writeln(`\r\n[${event.data || ""}]`);
                } else if (event.kind === "status") {
                    applyState(event.state);
                }
            };
            eventSource.onerror = () => setStatus("事件流重连中", false);
        }

        async function sendInput(text) {
            if (!connected || !text) return;
            try {
                await post("input", { text });
            } catch (error) {
                terminal.writeln(`\r\n[输入发送失败：${error.message}]`);
            }
        }

        let lastResize = "";
        function fitTerminal(sendResize = true) {
            try {
                fitAddon.fit();
            } catch {
                return;
            }
            const key = `${terminal.cols}x${terminal.rows}`;
            if (sendResize && key !== lastResize && connected) {
                lastResize = key;
                post("resize", {
                    columns: terminal.cols,
                    rows: terminal.rows
                }).catch(() => {});
            }
        }

        const resizeObserver = new ResizeObserver(() => {
            window.clearTimeout(pendingResize);
            pendingResize = window.setTimeout(() => fitTerminal(true), 60);
        });
        resizeObserver.observe(screen);
        terminal.onData((data) => sendInput(data));

        connectButton.addEventListener("click", async () => {
            const password = passwordInput.value;
            passwordInput.value = "";
            setStatus("SSH 连接中", false);
            try {
                await post("connect", {
                    username: userInput.value.trim(),
                    password,
                    port: Number(portInput.value) || 22
                });
            } catch (error) {
                setStatus(`连接失败：${error.message}`, false);
            }
        });
        disconnectButton.addEventListener("click", () => post("disconnect").catch(() => {}));
        actionButtons.forEach((button) => {
            button.addEventListener("click", async () => {
                const action = button.dataset.terminalControl;
                try {
                    if (action === "ctrl-c") {
                        await post("input", { text: "\u0003" });
                    } else if (action === "clear") {
                        await post("clear");
                        terminal.clear();
                    } else if (action === "container") {
                        await post("container");
                    } else if (action === "copy") {
                        const selection = terminal.getSelection();
                        if (selection) await navigator.clipboard.writeText(selection);
                    } else if (action === "paste") {
                        const text = await navigator.clipboard.readText();
                        terminal.paste(text);
                    }
                } catch (error) {
                    terminal.writeln(`\r\n[操作失败：${error.message}]`);
                }
            });
        });
        vehicleSelect.addEventListener("change", () => {
            vehicleId = vehicleSelect.value;
            activeVehicleId = vehicleId;
            terminal.reset();
            lastResize = "";
            passwordInput.value = "";
            fileController?.setVehicle(vehicleId);
            refreshState();
            openEvents();
        });

        openEvents();
        refreshState();
        window.setTimeout(() => fitTerminal(false), 80);
        cleanupPage = () => {
            disposed = true;
            window.clearTimeout(pendingResize);
            resizeObserver.disconnect();
            if (eventSource) eventSource.close();
            terminal.dispose();
            cleanupPage = null;
        };
    }

    function unmount() {
        if (cleanupPage) cleanupPage();
    }

    function mountSide(host, page, dashboard) {
        const vehicles = dashboard?.vehicles || [];
        let vehicleId = activeVehicleId || dashboard?.selected_vehicle_id || vehicles[0]?.id || "";
        let currentPath = "~";
        let currentScope = "host";
        let disposed = false;

        host.innerHTML = `
            <aside class="terminal-files">
                <div class="terminal-files-heading">
                    <h3>只读文件系统</h3>
                    <span>宿主机 / ClawPi 容器</span>
                </div>
                <div class="terminal-file-toolbar">
                    <select data-file-scope aria-label="文件系统范围">
                        <option value="host">宿主机</option>
                        <option value="container">ClawPi 容器</option>
                    </select>
                    <button type="button" data-file-action="up">上一级</button>
                    <button type="button" data-file-action="refresh">刷新</button>
                </div>
                <div class="terminal-file-toolbar">
                    <input data-file-path value="~" aria-label="远端路径">
                    <button type="button" data-file-action="go">转到</button>
                </div>
                <div class="terminal-file-toolbar">
                    <button type="button" data-file-action="home">用户目录</button>
                    <button type="button" data-file-action="ros">ROS 源码</button>
                </div>
                <div class="terminal-file-list" data-file-list>
                    <div class="terminal-file-message">连接 SSH 后可查看远端目录</div>
                </div>
                <section class="terminal-preview">
                    <header>
                        <span data-preview-path>只读文件预览</span>
                        <span data-preview-size>未选择文件</span>
                    </header>
                    <pre data-preview-body>选择普通文件后在此预览，最多读取前 256 KB。</pre>
                </section>
            </aside>
        `;

        const scopeSelect = host.querySelector("[data-file-scope]");
        const pathInput = host.querySelector("[data-file-path]");
        const list = host.querySelector("[data-file-list]");
        const previewPath = host.querySelector("[data-preview-path]");
        const previewSize = host.querySelector("[data-preview-size]");
        const previewBody = host.querySelector("[data-preview-body]");

        function formatSize(value) {
            const size = Number(value) || 0;
            if (size >= 1048576) return `${(size / 1048576).toFixed(1)} M`;
            if (size >= 1024) return `${(size / 1024).toFixed(1)} K`;
            return String(size);
        }

        function formatTime(value) {
            if (!value) return "--";
            const date = new Date(Number(value) * 1000);
            return Number.isNaN(date.getTime())
                ? "--"
                : `${String(date.getMonth() + 1).padStart(2, "0")}-${String(date.getDate()).padStart(2, "0")} ${String(date.getHours()).padStart(2, "0")}:${String(date.getMinutes()).padStart(2, "0")}`;
        }

        async function loadDirectory(path = currentPath) {
            if (!vehicleId) return;
            list.innerHTML = '<div class="terminal-file-message">正在读取目录…</div>';
            try {
                const response = await fetch(
                    `/api/terminal/files?vehicle_id=${encodeURIComponent(vehicleId)}&path=${encodeURIComponent(path)}&scope=${encodeURIComponent(currentScope)}`,
                    { cache: "no-store" }
                );
                const result = await response.json();
                if (!response.ok || result.ok === false) {
                    throw new Error(result.reason || `HTTP ${response.status}`);
                }
                currentPath = result.path || path;
                pathInput.value = currentPath;
                list.replaceChildren();
                if (!result.entries?.length) {
                    const empty = document.createElement("div");
                    empty.className = "terminal-file-message";
                    empty.textContent = "目录为空";
                    list.append(empty);
                    return;
                }
                result.entries.forEach((item) => {
                    const row = document.createElement("button");
                    row.type = "button";
                    row.className = "terminal-file-row";
                    row.innerHTML = `
                        <strong>${item.is_dir ? "▸ " : "  "}${escapeHtml(item.name)}</strong>
                        <span>${item.is_dir ? "目录" : formatSize(item.size)}</span>
                        <span>${formatTime(item.mtime)}</span>
                    `;
                    row.addEventListener("click", () => {
                        if (item.is_dir) {
                            loadDirectory(`${currentPath.replace(/\/$/, "")}/${item.name}`);
                        } else {
                            previewFile(`${currentPath.replace(/\/$/, "")}/${item.name}`);
                        }
                    });
                    list.append(row);
                });
            } catch (error) {
                list.innerHTML = `<div class="terminal-file-message">读取失败：${escapeHtml(error.message)}</div>`;
            }
        }

        async function previewFile(path) {
            previewPath.textContent = path;
            previewSize.textContent = "读取中";
            previewBody.textContent = "正在读取文件…";
            try {
                const response = await fetch(
                    `/api/terminal/file?vehicle_id=${encodeURIComponent(vehicleId)}&path=${encodeURIComponent(path)}&scope=${encodeURIComponent(currentScope)}`,
                    { cache: "no-store" }
                );
                const result = await response.json();
                if (!response.ok || result.ok === false) {
                    throw new Error(result.reason || `HTTP ${response.status}`);
                }
                previewPath.textContent = result.path;
                previewSize.textContent = `${formatSize(result.size)}${result.truncated ? " · 已截断" : ""}`;
                previewBody.textContent = result.binary
                    ? `二进制文件，不提供文本预览（${result.size} 字节）`
                    : result.text;
            } catch (error) {
                previewSize.textContent = "读取失败";
                previewBody.textContent = error.message;
            }
        }

        host.querySelector("[data-file-action='up']").addEventListener("click", () => {
            if (currentPath === "~" || currentPath === "/") return;
            loadDirectory(currentPath.replace(/\/[^/]+\/?$/, "") || "/");
        });
        host.querySelector("[data-file-action='refresh']").addEventListener("click", () => {
            loadDirectory(pathInput.value || currentPath);
        });
        host.querySelector("[data-file-action='go']").addEventListener("click", () => {
            loadDirectory(pathInput.value.trim() || "~");
        });
        host.querySelector("[data-file-action='home']").addEventListener("click", () => {
            loadDirectory("~");
        });
        host.querySelector("[data-file-action='ros']").addEventListener("click", () => {
            currentScope = "container";
            scopeSelect.value = "container";
            loadDirectory("/home/ubuntu/ros2_ws/src");
        });
        scopeSelect.addEventListener("change", () => {
            currentScope = scopeSelect.value;
            loadDirectory("~");
        });

        fileController = {
            setVehicle(nextVehicleId) {
                vehicleId = nextVehicleId;
                currentPath = "~";
                pathInput.value = "~";
                loadDirectory("~");
            },
            destroy() {
                disposed = true;
            }
        };
        loadDirectory("~");
    }

    function unmountSide(host) {
        fileController?.destroy();
        fileController = null;
        host.replaceChildren();
    }

    const api = window.AppNewPages;
    if (api) {
        api.register("terminal", { mount, unmount, mountSide, unmountSide });
    }
})();
