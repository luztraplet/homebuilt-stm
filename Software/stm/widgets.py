"""Small Tk helpers shared by the control window and the plot windows."""

import tkinter as tk


class Tooltip:
    """Explanation that appears while the mouse rests on a widget."""

    def __init__(self, widget, text):
        self.widget, self.text, self.tip = widget, text, None
        widget.bind("<Enter>", self.show, add="+")
        widget.bind("<Leave>", self.hide, add="+")

    def show(self, _=None):
        if self.tip is not None:
            return
        x = self.widget.winfo_rootx() + 16
        y = self.widget.winfo_rooty() + self.widget.winfo_height() + 4
        self.tip = tk.Toplevel(self.widget)
        self.tip.wm_overrideredirect(True)
        self.tip.wm_geometry(f"+{x}+{y}")
        tk.Label(self.tip, text=self.text, justify="left", bg="#ffffe0", relief="solid", bd=1, wraplength=460,
                 padx=4, pady=2).pack()

    def hide(self, _=None):
        if self.tip is not None:
            self.tip.destroy()
            self.tip = None
