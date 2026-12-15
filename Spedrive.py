#!/usr/bin/env python3
"""
Interfaz HMI VDA 5050 sobre MQTT (10.10.70.180:1883)
===================================================
Aplicación de escritorio en Python (Tkinter + paho-mqtt) para monitorizar
y controlar un robot AGV/AMR mediante el protocolo VDA 5050 en producción.

Funciones:
- Conexión MQTT directa al broker 10.10.70.180 en el puerto TCP 1883.
- Lectura en tiempo real del tópico `.../state`:
    * Nivel de batería (%), voltaje (V), estado de carga y salud (SoH).
    * Estado del robot: modo operativo (AUTOMATIC / MANUAL), conducción, pausa, E-Stop.
    * Estado de ejecución de órdenes (orderId, orderUpdateId, lastNodeId y estado de acciones).
    * Coordenadas actuales (X, Y en metros y orientación Theta en grados/radianes) + radar 2D.
- Escritura de comandos de elevación y descenso de plataforma en `.../instantActions`:
    * Botón Flecha Arriba (▲ SUBIR PLATAFORMA)
    * Botón Flecha Abajo (▼ BAJAR PLATAFORMA)

Requisitos:
    pip install paho-mqtt
"""

import json
import math
import queue
import time
import uuid
from datetime import datetime, timezone
import tkinter as tk
from tkinter import ttk, messagebox

try:
    import paho.mqtt.client as mqtt
    PAHO_AVAILABLE = True
except ImportError:
    PAHO_AVAILABLE = False


class VDA5050HMIApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("HMI VDA 5050 - Control AGV / AMR (10.10.70.180:1883)")
        self.root.geometry("1120x740")
        self.root.minsize(980, 660)
        self.root.configure(bg="#0f172a")

        # Cola segura entre hilos (MQTT -> GUI Tkinter)
        self.ui_queue = queue.Queue()

        # Estado MQTT y contadores VDA 5050
        self.client = None
        self.connected = False
        self.header_id_counter = 1

        # Variables de configuración de conexión
        self.var_host = tk.StringVar(value="10.10.70.180")
        self.var_port = tk.IntVar(value=1883)
        self.var_interface = tk.StringVar(value="uagv")
        self.var_version = tk.StringVar(value="v2")
        self.var_manufacturer = tk.StringVar(value="RobotManufacturer")
        self.var_serial = tk.StringVar(value="AGV-001")
        self.var_user = tk.StringVar(value="")
        self.var_pass = tk.StringVar(value="")
        self.var_action_mode = tk.StringVar(value="pick/drop")

        # Variables de telemetría
        self.var_conn_status = tk.StringVar(value="DESCONECTADO")
        self.var_last_update = tk.StringVar(value="Sin datos recibidos")

        # Batería
        self.var_bat_pct = tk.StringVar(value="-- %")
        self.var_bat_volt = tk.StringVar(value="-- V")
        self.var_bat_charging = tk.StringVar(value="Desconocido")
        self.var_bat_health = tk.StringVar(value="-- %")

        # Estado Robot
        self.var_op_mode = tk.StringVar(value="DESCONOCIDO")
        self.var_driving = tk.StringVar(value="DETENIDO")
        self.var_paused = tk.StringVar(value="NO")
        self.var_estop = tk.StringVar(value="OK (NONE)")

        # Órdenes
        self.var_order_id = tk.StringVar(value="Sin orden activa")
        self.var_order_update = tk.StringVar(value="0")
        self.var_last_node = tk.StringVar(value="--")

        # Coordenadas
        self.var_pos_x = tk.StringVar(value="0.000 m")
        self.var_pos_y = tk.StringVar(value="0.000 m")
        self.var_pos_theta = tk.StringVar(value="0.0° (0.00 rad)")
        self.var_map_id = tk.StringVar(value="default_map")

        # Estado interno para dibujo en mapa 2D
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_theta = 0.0
        self.trail_points = []

        self._setup_styles()
        self._build_ui()

        if not PAHO_AVAILABLE:
            self._log("ERROR: Librería 'paho-mqtt' no instalada. Ejecuta: pip install paho-mqtt", "ERROR")

        # Iniciar bucle de procesamiento de cola UI
        self.root.after(100, self._process_ui_queue)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _setup_styles(self):
        style = ttk.Style()
        style.theme_use("clam")

        style.configure("TFrame", background="#0f172a")
        style.configure("Card.TFrame", background="#1e293b", relief="flat")
        style.configure(
            "TLabel",
            background="#1e293b",
            foreground="#e2e8f0",
            font=("Segoe UI", 10),
        )
        style.configure(
            "TEntry",
            fieldbackground="#0f172a",
            foreground="#f8fafc",
            insertcolor="#f8fafc",
        )
        style.configure(
            "Treeview",
            background="#0f172a",
            foreground="#e2e8f0",
            fieldbackground="#0f172a",
            rowheight=24,
            font=("Consolas", 9),
        )
        style.configure(
            "Treeview.Heading",
            background="#334155",
            foreground="#f8fafc",
            font=("Segoe UI", 9, "bold"),
        )

    def _build_ui(self):
        # --- BARRA SUPERIOR ---
        top_bar = tk.Frame(self.root, bg="#0f172a", padx=14, pady=10)
        top_bar.pack(fill="x")

        tk.Label(
            top_bar,
            text="⚡ HMI VDA 5050  |  CONTROL & TELEMETRÍA AGV",
            bg="#0f172a",
            fg="#38bdf8",
            font=("Segoe UI", 14, "bold"),
        ).pack(side="left")

        self.lbl_conn_badge = tk.Label(
            top_bar,
            textvariable=self.var_conn_status,
            bg="#7f1d1d",
            fg="#fecaca",
            font=("Segoe UI", 10, "bold"),
            padx=12,
            pady=4,
        )
        self.lbl_conn_badge.pack(side="right")

        tk.Label(
            top_bar,
            textvariable=self.var_last_update,
            bg="#0f172a",
            fg="#94a3b8",
            font=("Segoe UI", 9),
            padx=14,
        ).pack(side="right")

        # --- PANEL DE CONEXIÓN MQTT / VDA 5050 ---
        conn_frame = tk.Frame(
            self.root,
            bg="#1e293b",
            padx=12,
            pady=10,
            highlightbackground="#334155",
            highlightthickness=1,
        )
        conn_frame.pack(fill="x", padx=14, pady=(0, 10))

        # Fila 1: Broker IP, Puerto, Tópicos VDA5050
        fields = [
            ("Broker IP:", self.var_host, 15),
            ("Puerto:", self.var_port, 6),
            ("Interface:", self.var_interface, 8),
            ("Versión:", self.var_version, 5),
            ("Fabricante:", self.var_manufacturer, 16),
            ("Serie (Serial):", self.var_serial, 12),
        ]
        for idx, (label_txt, var, width) in enumerate(fields):
            tk.Label(
                conn_frame,
                text=label_txt,
                bg="#1e293b",
                fg="#cbd5e1",
                font=("Segoe UI", 9, "bold"),
            ).grid(row=0, column=idx * 2, sticky="w", padx=(6 if idx > 0 else 0, 4), pady=2)

            entry = tk.Entry(
                conn_frame,
                textvariable=var,
                width=width,
                bg="#0f172a",
                fg="#f8fafc",
                insertbackground="#f8fafc",
                relief="flat",
                highlightbackground="#475569",
                highlightthickness=1,
                font=("Consolas", 10),
            )
            entry.grid(row=0, column=idx * 2 + 1, sticky="w", pady=2)

        # Fila 2: Credenciales opcionales y Botón Conectar
        tk.Label(conn_frame, text="Usuario:", bg="#1e293b", fg="#94a3b8", font=("Segoe UI", 9)).grid(
            row=1, column=0, sticky="w", pady=(8, 0)
        )
        tk.Entry(
            conn_frame,
            textvariable=self.var_user,
            width=15,
            bg="#0f172a",
            fg="#f8fafc",
            insertbackground="#f8fafc",
            relief="flat",
            highlightbackground="#475569",
            highlightthickness=1,
        ).grid(row=1, column=1, sticky="w", pady=(8, 0))

        tk.Label(conn_frame, text="Password:", bg="#1e293b", fg="#94a3b8", font=("Segoe UI", 9)).grid(
            row=1, column=2, sticky="w", padx=(6, 4), pady=(8, 0)
        )
        tk.Entry(
            conn_frame,
            textvariable=self.var_pass,
            show="*",
            width=12,
            bg="#0f172a",
            fg="#f8fafc",
            insertbackground="#f8fafc",
            relief="flat",
            highlightbackground="#475569",
            highlightthickness=1,
        ).grid(row=1, column=3, columnspan=2, sticky="w", pady=(8, 0))

        self.btn_connect = tk.Button(
            conn_frame,
            text="CONECTAR AL BROKER",
            command=self._toggle_connection,
            bg="#0284c7",
            fg="white",
            activebackground="#0369a1",
            activeforeground="white",
            relief="flat",
            font=("Segoe UI", 9, "bold"),
            padx=16,
            pady=4,
            cursor="hand2",
        )
        self.btn_connect.grid(row=1, column=9, columnspan=3, sticky="e", pady=(8, 0))

        # --- CONTENEDOR PRINCIPAL (3 COLUMNAS) ---
        main_grid = tk.Frame(self.root, bg="#0f172a")
        main_grid.pack(fill="both", expand=True, padx=14, pady=(0, 10))
        main_grid.columnconfigure(0, weight=1)
        main_grid.columnconfigure(1, weight=1)
        main_grid.columnconfigure(2, weight=1)
        main_grid.rowconfigure(0, weight=1)
        main_grid.rowconfigure(1, weight=1)

        # ---------------------------------------------------------
        # TARJETA 1: LECTURA DE BATERÍA
        # ---------------------------------------------------------
        card_bat = self._create_card(main_grid, "🔋 ESTADO DE BATERÍA (batteryState)", 0, 0)
        tk.Label(
            card_bat,
            textvariable=self.var_bat_pct,
            bg="#1e293b",
            fg="#4ade80",
            font=("Consolas", 28, "bold"),
        ).pack(anchor="w", pady=(4, 6))

        self.bat_progress = ttk.Progressbar(
            card_bat, orient="horizontal", length=220, mode="determinate", maximum=100
        )
        self.bat_progress.pack(fill="x", pady=(0, 10))

        bat_details = tk.Frame(card_bat, bg="#1e293b")
        bat_details.pack(fill="x")
        self._add_kv_row(bat_details, "Voltaje:", self.var_bat_volt, 0)
        self._add_kv_row(bat_details, "Cargando:", self.var_bat_charging, 1)
        self._add_kv_row(bat_details, "Salud (SoH):", self.var_bat_health, 2)

        # ---------------------------------------------------------
        # TARJETA 2: ESTADO DEL ROBOT (MANUAL / AUTO / SEGURIDAD)
        # ---------------------------------------------------------
        card_robot = self._create_card(main_grid, "🤖 ESTADO DEL ROBOT (operatingMode)", 0, 1)

        self.lbl_op_mode = tk.Label(
            card_robot,
            textvariable=self.var_op_mode,
            bg="#334155",
            fg="#f8fafc",
            font=("Segoe UI", 16, "bold"),
            pady=10,
        )
        self.lbl_op_mode.pack(fill="x", pady=(6, 12))

        robot_details = tk.Frame(card_robot, bg="#1e293b")
        robot_details.pack(fill="x")
        self._add_kv_row(robot_details, "Movimiento (driving):", self.var_driving, 0)
        self._add_kv_row(robot_details, "Pausado (paused):", self.var_paused, 1)
        self._add_kv_row(robot_details, "Parada Emergencia (eStop):", self.var_estop, 2)

        # ---------------------------------------------------------
        # TARJETA 3: CONTROL DE PLATAFORMA (ELEVACIÓN / DESCENSO)
        # ---------------------------------------------------------
        card_lift = self._create_card(main_grid, "🏗️ CONTROL DE PLATAFORMA (instantActions)", 0, 2)

        mode_row = tk.Frame(card_lift, bg="#1e293b")
        mode_row.pack(fill="x", pady=(2, 8))
        tk.Label(mode_row, text="Acción VDA5050:", bg="#1e293b", fg="#94a3b8", font=("Segoe UI", 9)).pack(side="left")
        combo_action = ttk.Combobox(
            mode_row,
            textvariable=self.var_action_mode,
            values=["pick/drop", "liftUp/liftDown"],
            state="readonly",
            width=16,
        )
        combo_action.pack(side="right")

        btn_frame = tk.Frame(card_lift, bg="#1e293b")
        btn_frame.pack(fill="both", expand=True, pady=4)
        btn_frame.columnconfigure(0, weight=1)
        btn_frame.columnconfigure(1, weight=1)

        self.btn_lift_up = tk.Button(
            btn_frame,
            text="▲\nSUBIR\nPLATAFORMA",
            command=lambda: self.send_platform_action("UP"),
            bg="#15803d",
            fg="white",
            activebackground="#166534",
            activeforeground="white",
            font=("Segoe UI", 11, "bold"),
            relief="flat",
            cursor="hand2",
            pady=14,
        )
        self.btn_lift_up.grid(row=0, column=0, sticky="nsew", padx=(0, 6))

        self.btn_lift_down = tk.Button(
            btn_frame,
            text="▼\nBAJAR\nPLATAFORMA",
            command=lambda: self.send_platform_action("DOWN"),
            bg="#b45309",
            fg="white",
            activebackground="#92400e",
            activeforeground="white",
            font=("Segoe UI", 11, "bold"),
            relief="flat",
            cursor="hand2",
            pady=14,
        )
        self.btn_lift_down.grid(row=0, column=1, sticky="nsew", padx=(6, 0))

        # ---------------------------------------------------------
        # TARJETA 4: EJECUCIÓN DE ÓRDENES (orderId & actionStates)
        # ---------------------------------------------------------
        card_orders = self._create_card(main_grid, "📋 EJECUCIÓN DE ÓRDENES Y ACCIONES", 1, 0, colspan=2)

        ord_top = tk.Frame(card_orders, bg="#1e293b")
        ord_top.pack(fill="x", pady=(2, 8))

        tk.Label(ord_top, text="Order ID:", bg="#1e293b", fg="#94a3b8", font=("Segoe UI", 9, "bold")).pack(side="left")
        tk.Label(
            ord_top, textvariable=self.var_order_id, bg="#1e293b", fg="#38bdf8", font=("Consolas", 11, "bold")
        ).pack(side="left", padx=(4, 16))

        tk.Label(ord_top, text="Update ID:", bg="#1e293b", fg="#94a3b8", font=("Segoe UI", 9, "bold")).pack(side="left")
        tk.Label(
            ord_top, textvariable=self.var_order_update, bg="#1e293b", fg="#f8fafc", font=("Consolas", 11, "bold")
        ).pack(side="left", padx=(4, 16))

        tk.Label(ord_top, text="Último Nodo:", bg="#1e293b", fg="#94a3b8", font=("Segoe UI", 9, "bold")).pack(side="left")
        tk.Label(
            ord_top, textvariable=self.var_last_node, bg="#1e293b", fg="#fbbf24", font=("Consolas", 11, "bold")
        ).pack(side="left", padx=(4, 16))

        cols = ("actionId", "actionType", "actionStatus", "resultDescription")
        self.tree_actions = ttk.Treeview(card_orders, columns=cols, show="headings", height=5)
        self.tree_actions.heading("actionId", text="Action ID")
        self.tree_actions.heading("actionType", text="Tipo Acción")
        self.tree_actions.heading("actionStatus", text="Estado")
        self.tree_actions.heading("resultDescription", text="Resultado / Descripción")

        self.tree_actions.column("actionId", width=150)
        self.tree_actions.column("actionType", width=110)
        self.tree_actions.column("actionStatus", width=110)
        self.tree_actions.column("resultDescription", width=220)
        self.tree_actions.pack(fill="both", expand=True)

        # ---------------------------------------------------------
        # TARJETA 5: COORDENADAS ACTUALES (agvPosition + RADAR 2D)
        # ---------------------------------------------------------
        card_pos = self._create_card(main_grid, "📍 COORDENADAS ACTUALES (agvPosition)", 1, 2)

        pos_grid = tk.Frame(card_pos, bg="#1e293b")
        pos_grid.pack(fill="x", pady=(0, 6))
        self._add_kv_row(pos_grid, "Posición X:", self.var_pos_x, 0)
        self._add_kv_row(pos_grid, "Posición Y:", self.var_pos_y, 1)
        self._add_kv_row(pos_grid, "Orientación θ:", self.var_pos_theta, 2)
        self._add_kv_row(pos_grid, "Mapa (mapId):", self.var_map_id, 3)

        self.canvas_map = tk.Canvas(
            card_pos, bg="#0f172a", height=140, highlightbackground="#334155", highlightthickness=1
        )
        self.canvas_map.pack(fill="both", expand=True)
        self.canvas_map.bind("<Configure>", lambda e: self._draw_radar())

        # --- CONSOLA DE LOGS INFERIOR ---
        log_frame = tk.Frame(
            self.root, bg="#1e293b", padx=10, pady=6, highlightbackground="#334155", highlightthickness=1
        )
        log_frame.pack(fill="x", padx=14, pady=(0, 12))

        tk.Label(
            log_frame,
            text="CONSOLA DE MENSAJES MQTT / VDA 5050",
            bg="#1e293b",
            fg="#94a3b8",
            font=("Segoe UI", 8, "bold"),
        ).pack(anchor="w")

        self.txt_log = tk.Text(
            log_frame,
            height=5,
            bg="#0f172a",
            fg="#cbd5e1",
            font=("Consolas", 9),
            relief="flat",
            state="disabled",
        )
        self.txt_log.pack(fill="x", pady=(4, 0))

    def _create_card(self, parent, title: str, row: int, col: int, colspan: int = 1) -> tk.Frame:
        frame = tk.Frame(
            parent,
            bg="#1e293b",
            padx=12,
            pady=10,
            highlightbackground="#334155",
            highlightthickness=1,
        )
        frame.grid(row=row, column=col, columnspan=colspan, sticky="nsew", padx=5, pady=5)
        tk.Label(
            frame,
            text=title,
            bg="#1e293b",
            fg="#94a3b8",
            font=("Segoe UI", 9, "bold"),
        ).pack(anchor="w")
        return frame

    def _add_kv_row(self, parent, label_text: str, var: tk.StringVar, row: int):
        tk.Label(parent, text=label_text, bg="#1e293b", fg="#94a3b8", font=("Segoe UI", 9)).grid(
            row=row, column=0, sticky="w", pady=2
        )
        tk.Label(parent, textvariable=var, bg="#1e293b", fg="#f8fafc", font=("Consolas", 10, "bold")).grid(
            row=row, column=1, sticky="e", pady=2
        )
        parent.columnconfigure(1, weight=1)

    def _get_base_topic(self) -> str:
        iface = self.var_interface.get().strip() or "uagv"
        ver = self.var_version.get().strip() or "v2"
        manu = self.var_manufacturer.get().strip() or "RobotManufacturer"
        serial = self.var_serial.get().strip() or "AGV-001"
        return f"{iface}/{ver}/{manu}/{serial}"

    def _log(self, msg: str, level: str = "INFO"):
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        line = f"[{ts}] [{level}] {msg}\n"
        self.txt_log.configure(state="normal")
        self.txt_log.insert("end", line)
        self.txt_log.see("end")
        if int(self.txt_log.index("end-1c").split(".")[0]) > 200:
            self.txt_log.delete("1.0", "2.0")
        self.txt_log.configure(state="disabled")

    # =========================================================
    # CONEXIÓN MQTT
    # =========================================================
    def _toggle_connection(self):
        if self.connected:
            self._disconnect_mqtt()
        else:
            self._connect_mqtt()

    def _connect_mqtt(self):
        if not PAHO_AVAILABLE:
            messagebox.showerror(
                "Dependencia faltante",
                "No se encontró la librería 'paho-mqtt'.\nInstálala ejecutando: pip install paho-mqtt",
            )
            return

        host = self.var_host.get().strip()
        try:
            port = int(self.var_port.get())
        except ValueError:
            messagebox.showerror("Puerto inválido", "El puerto MQTT debe ser un número entero (ej. 1883).")
            return

        try:
            if hasattr(mqtt, "CallbackAPIVersion"):
                self.client = mqtt.Client(
                    callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
                    client_id=f"hmi_vda5050_{uuid.uuid4().hex[:8]}",
                )
            else:
                self.client = mqtt.Client(client_id=f"hmi_vda5050_{uuid.uuid4().hex[:8]}")

            user = self.var_user.get().strip()
            pwd = self.var_pass.get().strip()
            if user:
                self.client.username_pw_set(user, pwd)

            self.client.on_connect = self._on_mqtt_connect
            self.client.on_disconnect = self._on_mqtt_disconnect
            self.client.on_message = self._on_mqtt_message

            self._log(f"Conectando al broker MQTT {host}:{port}...", "MQTT")
            self.var_conn_status.set("CONECTANDO...")
            self.lbl_conn_badge.configure(bg="#854d0e", fg="#fef08a")

            self.client.connect_async(host, port, keepalive=30)
            self.client.loop_start()
        except Exception as e:
            self._log(f"Error al iniciar conexión MQTT: {e}", "ERROR")
            self.var_conn_status.set("ERROR CONEXIÓN")
            self.lbl_conn_badge.configure(bg="#7f1d1d", fg="#fecaca")

    def _disconnect_mqtt(self):
        if self.client:
            try:
                self.client.loop_stop()
                self.client.disconnect()
            except Exception:
                pass
            self.client = None
        self.connected = False
        self.var_conn_status.set("DESCONECTADO")
        self.lbl_conn_badge.configure(bg="#7f1d1d", fg="#fecaca")
        self.btn_connect.configure(text="CONECTAR AL BROKER", bg="#0284c7")
        self._log("Desconectado del broker MQTT.", "MQTT")

    def _on_mqtt_connect(self, client, userdata, flags, reason_code, properties=None):
        rc = reason_code.value if hasattr(reason_code, "value") else reason_code
        if rc == 0:
            base = self._get_base_topic()
            state_topic = f"{base}/state"
            conn_topic = f"{base}/connection"
            client.subscribe([(state_topic, 0), (conn_topic, 1)])
            self.ui_queue.put(("CONNECTED", state_topic))
        else:
            self.ui_queue.put(("CONN_FAIL", f"Código rechazo broker: {rc}"))

    def _on_mqtt_disconnect(self, client, userdata, disconnect_flags, reason_code=None, properties=None):
        self.ui_queue.put(("DISCONNECTED", ""))

    def _on_mqtt_message(self, client, userdata, msg):
        try:
            payload = json.loads(msg.payload.decode("utf-8"))
            self.ui_queue.put(("STATE_MSG", (msg.topic, payload)))
        except Exception as e:
            self.ui_queue.put(("LOG", (f"Error parseando JSON en {msg.topic}: {e}", "ERROR")))

    # =========================================================
    # ENVÍO DE COMANDOS DE PLATAFORMA (instantActions)
    # =========================================================
    def send_platform_action(self, direction: str):
        """
        Publica un mensaje VDA 5050 instantActions para elevar ('UP') o bajar ('DOWN')
        la plataforma del robot.
        """
        if not self.connected or not self.client:
            messagebox.showwarning(
                "Sin conexión",
                "Conéctate primero al broker 10.10.70.180:1883 para enviar comandos al robot.",
            )
            return

        mode = self.var_action_mode.get()
        if mode == "pick/drop":
            action_type = "pick" if direction == "UP" else "drop"
        else:
            action_type = "liftUp" if direction == "UP" else "liftDown"

        action_id = f"platform_{direction.lower()}_{int(time.time())}"
        now_iso = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"

        payload = {
            "headerId": self.header_id_counter,
            "timestamp": now_iso,
            "version": "2.0.0",
            "manufacturer": self.var_manufacturer.get().strip() or "RobotManufacturer",
            "serialNumber": self.var_serial.get().strip() or "AGV-001",
            "actions": [
                {
                    "actionType": action_type,
                    "actionId": action_id,
                    "blockingType": "HARD",
                    "actionDescription": f"Comando HMI: {'Elevar' if direction == 'UP' else 'Bajar'} plataforma",
                    "actionParameters": [
                        {"key": "direction", "value": direction}
                    ],
                }
            ],
        }
        self.header_id_counter += 1
        topic = f"{self._get_base_topic()}/instantActions"
        json_str = json.dumps(payload)

        info = self.client.publish(topic, json_str, qos=1)
        if info.rc == mqtt.MQTT_ERR_SUCCESS:
            self._log(f"TX [{topic}] -> actionType='{action_type}' (actionId={action_id})", "TX")
        else:
            self._log(f"Fallo al publicar en {topic} (rc={info.rc})", "ERROR")

    # =========================================================
    # PROCESAMIENTO DE TELEMETRÍA VDA 5050 (/state)
    # =========================================================
    def _update_from_vda5050_state(self, state: dict):
        self.var_last_update.set(f"Último /state: {datetime.now().strftime('%H:%M:%S')}")

        # 1. Batería
        bat = state.get("batteryState", {})
        charge = bat.get("batteryCharge")
        if charge is not None:
            self.var_bat_pct.set(f"{charge:.1f} %")
            self.bat_progress["value"] = max(0, min(100, float(charge)))
        voltage = bat.get("batteryVoltage")
        if voltage is not None:
            self.var_bat_volt.set(f"{voltage:.2f} V")
        charging = bat.get("charging")
        if charging is not None:
            self.var_bat_charging.set("SÍ (En carga)" if charging else "NO (Descargando)")
        health = bat.get("batteryHealth")
        if health is not None:
            self.var_bat_health.set(f"{health} %")

        # 2. Estado del Robot (Manual / Automático / Seguridad)
        op_mode = state.get("operatingMode", "DESCONOCIDO")
        self.var_op_mode.set(op_mode)
        if op_mode == "AUTOMATIC":
            self.lbl_op_mode.configure(bg="#15803d", fg="#dcfce7")
        elif op_mode in ("MANUAL", "SEMIAUTOMATIC", "TEACHIN"):
            self.lbl_op_mode.configure(bg="#b45309", fg="#fef3c7")
        else:
            self.lbl_op_mode.configure(bg="#334155", fg="#f8fafc")

        driving = state.get("driving")
        if driving is not None:
            self.var_driving.set("EN MOVIMIENTO" if driving else "DETENIDO")

        paused = state.get("paused")
        if paused is not None:
            self.var_paused.set("SÍ (PAUSADO)" if paused else "NO")

        safety = state.get("safetyState", {})
        estop = safety.get("eStop", "NONE")
        if estop and estop != "NONE":
            self.var_estop.set(f"¡ACTIVO! ({estop})")
        else:
            self.var_estop.set("OK (NONE)")

        # 3. Ejecución de Órdenes y Acciones
        order_id = state.get("orderId", "")
        self.var_order_id.set(order_id if order_id else "Sin orden activa")
        self.var_order_update.set(str(state.get("orderUpdateId", 0)))
        self.var_last_node.set(state.get("lastNodeId") or "--")

        action_states = state.get("actionStates", [])
        for row in self.tree_actions.get_children():
            self.tree_actions.delete(row)
        for act in action_states:
            self.tree_actions.insert(
                "",
                "end",
                values=(
                    act.get("actionId", "-"),
                    act.get("actionType", "-"),
                    act.get("actionStatus", "-"),
                    act.get("resultDescription", ""),
                ),
            )

        # 4. Coordenadas Actuales (agvPosition)
        pos = state.get("agvPosition", {})
        if pos:
            self.robot_x = float(pos.get("x", 0.0))
            self.robot_y = float(pos.get("y", 0.0))
            self.robot_theta = float(pos.get("theta", 0.0))
            deg = math.degrees(self.robot_theta)

            self.var_pos_x.set(f"{self.robot_x:.3f} m")
            self.var_pos_y.set(f"{self.robot_y:.3f} m")
            self.var_pos_theta.set(f"{deg:.1f}° ({self.robot_theta:.2f} rad)")
            self.var_map_id.set(pos.get("mapId", "default_map"))

            self.trail_points.append((self.robot_x, self.robot_y))
            if len(self.trail_points) > 60:
                self.trail_points.pop(0)
            self._draw_radar()

    def _draw_radar(self):
        c = self.canvas_map
        c.delete("all")
        w = c.winfo_width() or 300
        h = c.winfo_height() or 140
        cx, cy = w / 2, h / 2
        scale = 14.0  # píxeles por metro

        step = int(scale)
        for gx in range(int(cx % step), w, step):
            c.create_line(gx, 0, gx, h, fill="#1e293b")
        for gy in range(int(cy % step), h, step):
            c.create_line(0, gy, w, gy, fill="#1e293b")

        c.create_line(0, cy, w, cy, fill="#334155", dash=(3, 3))
        c.create_line(cx, 0, cx, h, fill="#334155", dash=(3, 3))

        if len(self.trail_points) > 1:
            pts = []
            for px, py in self.trail_points:
                pts.extend([cx + px * scale, cy - py * scale])
            c.create_line(*pts, fill="#0284c7", width=2)

        rx = cx + self.robot_x * scale
        ry = cy - self.robot_y * scale
        r = 8
        c.create_oval(rx - r, ry - r, rx + r, ry + r, fill="#38bdf8", outline="#f8fafc", width=2)

        hx = rx + math.cos(self.robot_theta) * 16
        hy = ry - math.sin(self.robot_theta) * 16
        c.create_line(rx, ry, hx, hy, fill="#fbbf24", width=2, arrow=tk.LAST)

    # =========================================================
    # BUCLE DE COLA SEGURA PARA INTERFAZ TKINTER
    # =========================================================
    def _process_ui_queue(self):
        try:
            while True:
                event, data = self.ui_queue.get_nowait()
                if event == "CONNECTED":
                    self.connected = True
                    self.var_conn_status.set(f"CONECTADO ({self.var_host.get()}:{self.var_port.get()})")
                    self.lbl_conn_badge.configure(bg="#15803d", fg="#dcfce7")
                    self.btn_connect.configure(text="DESCONECTAR", bg="#dc2626")
                    self._log(f"Conectado con éxito. Suscrito a: {data}", "MQTT")
                elif event == "CONN_FAIL":
                    self.connected = False
                    self.var_conn_status.set("RECHAZADO")
                    self.lbl_conn_badge.configure(bg="#7f1d1d", fg="#fecaca")
                    self._log(f"Conexión fallida: {data}", "ERROR")
                elif event == "DISCONNECTED":
                    if self.connected:
                        self.connected = False
                        self.var_conn_status.set("DESCONECTADO")
                        self.lbl_conn_badge.configure(bg="#7f1d1d", fg="#fecaca")
                        self.btn_connect.configure(text="CONECTAR AL BROKER", bg="#0284c7")
                        self._log("Se perdió la conexión con el broker MQTT.", "WARN")
                elif event == "STATE_MSG":
                    topic, payload = data
                    if topic.endswith("/state"):
                        self._update_from_vda5050_state(payload)
                elif event == "LOG":
                    msg, lvl = data
                    self._log(msg, lvl)
        except queue.Empty:
            pass
        finally:
            self.root.after(100, self._process_ui_queue)

    def _on_close(self):
        self._disconnect_mqtt()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    app = VDA5050HMIApp(root)
    root.mainloop()
