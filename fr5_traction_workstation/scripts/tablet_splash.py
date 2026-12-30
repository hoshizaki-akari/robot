#!/usr/bin/python3
"""Show the local startup window while the tablet supervisor starts Firefox."""

import argparse
from collections import deque
from pathlib import Path

import gi

gi.require_version("Gtk", "3.0")
gi.require_version("Gdk", "3.0")
gi.require_version("Pango", "1.0")
from gi.repository import Gdk, Gtk, Pango


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--fullscreen", action="store_true")
    parser.add_argument("--recovery-log", type=Path)
    args = parser.parse_args()
    available, _ = Gtk.init_check()
    if not available:
        raise SystemExit("No graphical display for the workstation splash")

    window = Gtk.Window(title="骨伤牵引机器人工作站")
    window.set_decorated(False)
    window.set_resizable(args.fullscreen)
    window.set_accept_focus(bool(args.recovery_log))
    window.set_keep_above(True)
    window.set_skip_taskbar_hint(True)
    window.set_position(Gtk.WindowPosition.CENTER)
    window.get_style_context().add_class("splash-screen")
    if args.fullscreen:
        window.fullscreen()

    card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=14)
    card.set_halign(Gtk.Align.CENTER)
    card.set_valign(Gtk.Align.CENTER)
    card.get_style_context().add_class("splash-card")
    title = Gtk.Label(label="骨伤牵引机器人工作站")
    title.get_style_context().add_class("splash-title")
    status = 1
    card.add(title)
    if args.recovery_log:
        with args.recovery_log.open(encoding="utf-8", errors="replace") as log:
            details = "".join(deque(log, maxlen=10)).strip()
        card.add(Gtk.Label(label="工作站启动失败"))
        message = Gtk.Label(label=details)
        message.set_xalign(0)
        message.set_line_wrap(True)
        message.set_line_wrap_mode(Pango.WrapMode.WORD_CHAR)
        message.set_max_width_chars(72)
        card.add(message)
        actions = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=10)
        actions.set_halign(Gtk.Align.CENTER)

        def finish(_button, result):
            nonlocal status
            status = result
            window.destroy()

        for label, result in (("重试", 10), ("返回登录界面", 11)):
            button = Gtk.Button(label=label)
            button.connect("clicked", finish, result)
            actions.add(button)
        card.add(actions)
    else:
        loading = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=10)
        loading.set_halign(Gtk.Align.CENTER)
        spinner = Gtk.Spinner()
        spinner.start()
        loading.add(spinner)
        loading.add(Gtk.Label(label="正在启动…"))
        card.add(loading)
    window.add(card)

    stylesheet = Gtk.CssProvider()
    stylesheet.load_from_data(b"""
        .splash-screen { background: #111d2d; }
        .splash-card { background: #1e3a5f; color: #dbeafe; border-radius: 12px;
                      padding: 36px 44px; font-size: 15px; }
        .splash-title { color: #fff; font-size: 24px; font-weight: bold; }
    """)
    Gtk.StyleContext.add_provider_for_screen(
        Gdk.Screen.get_default(), stylesheet, Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION
    )
    window.connect("destroy", Gtk.main_quit)
    window.show_all()
    Gtk.main()
    return status


if __name__ == "__main__":
    raise SystemExit(main())
