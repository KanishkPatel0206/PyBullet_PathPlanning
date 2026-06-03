"""
hud.py (Tkinter Version)
Renders a separate 2D dashboard window for the simulation.
"""

import tkinter as tk
from tkinter import font
from typing import Dict
from collections import deque

# Colors (Dark Theme)
BG_COLOR = "#1e1e2e"
FG_COLOR = "#cdd6f4"
TITLE_COLOR = "#89b4fa"
LOG_BG = "#181825"

STATUS_COLORS: Dict[str, str] = {
    "BOOTING":             "#a6adc8",
    "MAPPING":             "#89dceb",
    "PLANNING":            "#f9e2af",
    "NAVIGATING":          "#a6e3a1",
    "DESTINATION REACHED": "#94e2d5",
    "NO PATH FOUND":       "#f38ba8",
}


class HUD:
    def __init__(self) -> None:
        self.root = tk.Tk()
        self.root.title("AGV Auto-Nav Dashboard")
        self.root.geometry("350x500")  # Increased height for the button
        self.root.configure(bg=BG_COLOR)
        self.root.geometry("+50+50")
        
        # Fonts
        self.title_font = font.Font(family="Consolas", size=16, weight="bold")
        self.main_font = font.Font(family="Consolas", size=12)
        self.log_font = font.Font(family="Consolas", size=10)

        # State Variables
        self.status_var = tk.StringVar(value="STATUS   : BOOTING")
        self.path_var = tk.StringVar(value="PATH LEN : 0 steps")
        self.step_var = tk.StringVar(value="STEP     : 0 / 0")
        self._log_lines: deque[str] = deque(maxlen=8)
        
        # NEW: Camera State (Defaults to False/Free mode)
        self.auto_follow_var = tk.BooleanVar(value=False)

        self._build_ui()

    def _build_ui(self) -> None:
        """Constructs the Tkinter widgets."""
        tk.Label(self.root, text="[ AGV AUTO-NAV ]", font=self.title_font, bg=BG_COLOR, fg=TITLE_COLOR, pady=10).pack()
        tk.Frame(self.root, height=2, bg="#45475a").pack(fill=tk.X, padx=20, pady=5)

        self.lbl_status = tk.Label(self.root, textvariable=self.status_var, font=self.main_font, bg=BG_COLOR, fg=STATUS_COLORS["BOOTING"], anchor="w")
        self.lbl_status.pack(fill=tk.X, padx=20, pady=2)

        tk.Label(self.root, text="ALGO     : A* (Manhattan)", font=self.main_font, bg=BG_COLOR, fg=FG_COLOR, anchor="w").pack(fill=tk.X, padx=20, pady=2)
        tk.Label(self.root, textvariable=self.path_var, font=self.main_font, bg=BG_COLOR, fg=FG_COLOR, anchor="w").pack(fill=tk.X, padx=20, pady=2)
        tk.Label(self.root, textvariable=self.step_var, font=self.main_font, bg=BG_COLOR, fg=FG_COLOR, anchor="w").pack(fill=tk.X, padx=20, pady=2)

        tk.Frame(self.root, height=2, bg="#45475a").pack(fill=tk.X, padx=20, pady=10)

        # NEW: Interactive Camera Button
        self.btn_camera = tk.Button(
            self.root, 
            text="🎥 CAMERA: FREE MODE", 
            font=self.main_font, 
            bg="#313244", 
            fg="#f38ba8", # Reddish
            activebackground="#45475a",
            activeforeground="#cdd6f4",
            relief=tk.FLAT,
            command=self._toggle_camera
        )
        self.btn_camera.pack(fill=tk.X, padx=20, pady=5)

        tk.Frame(self.root, height=2, bg="#45475a").pack(fill=tk.X, padx=20, pady=10)

        # Log Box
        tk.Label(self.root, text="EVENT LOG:", font=self.main_font, bg=BG_COLOR, fg=FG_COLOR, anchor="w").pack(fill=tk.X, padx=20)
        self.log_box = tk.Listbox(self.root, font=self.log_font, bg=LOG_BG, fg=FG_COLOR, borderwidth=0, highlightthickness=0)
        self.log_box.pack(fill=tk.BOTH, expand=True, padx=20, pady=5)

    def _toggle_camera(self) -> None:
        """Toggles the boolean state and updates the button visually."""
        current = self.auto_follow_var.get()
        self.auto_follow_var.set(not current)
        
        if self.auto_follow_var.get():
            self.btn_camera.config(text="🎥 CAMERA: AUTO-FOLLOW", fg="#a6e3a1") # Greenish
            self.log("Camera switched to Auto-Follow")
        else:
            self.btn_camera.config(text="🎥 CAMERA: FREE MODE", fg="#f38ba8") # Reddish
            self.log("Camera switched to Free Mode")

    @property
    def auto_follow(self) -> bool:
        """Allows main.py to read the current camera mode seamlessly."""
        return self.auto_follow_var.get()

    # ─── Public API ──────────────────────────────────────────────────────────

    def set_status(self, status: str) -> None:
        self.status_var.set(f"STATUS   : {status}")
        color = STATUS_COLORS.get(status, FG_COLOR)
        self.lbl_status.config(fg=color)

    def set_path_length(self, n: int) -> None:
        self.path_var.set(f"PATH LEN : {n} steps")

    def set_step(self, step: int, total: int) -> None:
        self.step_var.set(f"STEP     : {step} / {total}")

    def log(self, msg: str) -> None:
        self._log_lines.append(f">> {msg}")
        self.log_box.delete(0, tk.END)
        for line in self._log_lines:
            self.log_box.insert(tk.END, line)
            
    def update(self) -> None:
        try:
            self.root.update()
        except tk.TclError:
            pass