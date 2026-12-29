#!/usr/bin/env python3
from itertools import chain
import json
import os
from importlib.resources import files
from openpilot.common.basedir import BASEDIR
from openpilot.selfdrive.ui.translations.potools import POEntry, extract_strings, generate_pot, merge_po, init_po

SYSTEM_UI_DIR = os.path.join(BASEDIR, "openpilot/system", "ui")
UI_DIR = files("openpilot.selfdrive.ui")
TRANSLATIONS_DIR = UI_DIR.joinpath("translations")

LANGUAGES_FILE = os.path.join(str(TRANSLATIONS_DIR), "languages.json")
POT_FILE = os.path.join(str(TRANSLATIONS_DIR), "app.pot")
OFFROAD_ALERTS_FILE = os.path.join(BASEDIR, "openpilot/selfdrive/selfdrived/alerts_offroad.json")


def update_translations():
  files = []
  for root, _, filenames in chain(os.walk(SYSTEM_UI_DIR),
                                  os.walk(os.path.join(str(UI_DIR), "widgets")),
                                  os.walk(os.path.join(str(UI_DIR), "layouts")),
                                  os.walk(os.path.join(str(UI_DIR), "onroad")),
                                  os.walk(os.path.join(str(UI_DIR), "mici")),
                                  os.walk(os.path.join(str(UI_DIR), "sunnypilot"))):
    for filename in filenames:
      if filename.endswith(".py"):
        files.append(os.path.relpath(os.path.join(root, filename), BASEDIR))

  # Onroad alerts are produced outside the UI process. Their text is rendered
  # through multilang.trf() at the UI boundary, so include the alert sources in
  # the catalog while keeping selfdrived's control and logging behavior intact.
  files.extend([
    "openpilot/selfdrive/selfdrived/events.py",
    "openpilot/sunnypilot/selfdrive/selfdrived/events.py",
    "openpilot/sunnypilot/selfdrive/selfdrived/events_base.py",
  ])

  # Extract translatable strings and generate .pot template
  entries = extract_strings(files, BASEDIR)

  # Offroad alerts are loaded dynamically from JSON and translated when they
  # reach the UI. Include their source text in the catalog just like onroad
  # alerts extracted from events.py.
  with open(OFFROAD_ALERTS_FILE, encoding="utf-8") as f:
    offroad_alerts = json.load(f)
  known_msgids = {entry.msgid for entry in entries}
  for config in offroad_alerts.values():
    text = config.get("text", "")
    if text and text not in known_msgids:
      entries.append(POEntry(msgid=text, source_refs=["openpilot/selfdrive/selfdrived/alerts_offroad.json"]))
      known_msgids.add(text)

  generate_pot(entries, POT_FILE)

  # Generate/update translation files for each language
  with open(LANGUAGES_FILE, encoding="utf-8") as f:
    languages = json.load(f)

  for name in languages.values():
    po_file = os.path.join(str(TRANSLATIONS_DIR), f"app_{name}.po")
    if os.path.exists(po_file):
      merge_po(po_file, POT_FILE)
    else:
      init_po(POT_FILE, po_file, name)


if __name__ == "__main__":
  update_translations()
