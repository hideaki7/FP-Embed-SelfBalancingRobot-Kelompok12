import os

Import("env")

project_dir = env["PROJECT_DIR"]
html_path = os.path.join(project_dir, "web", "index.html")
header_path = os.path.join(project_dir, "src", "web_ui.h")

if os.path.exists(html_path):
    with open(html_path, "r", encoding="utf-8") as f:
        html = f.read()

    if ")RAW_UI\"" in html:
        raise ValueError("web/index.html must not contain ')RAW_UI\"'")

    header = (
        "#pragma once\n"
        "#include <pgmspace.h>\n\n"
        "// Auto-generated from web/index.html by scripts/embed_web.py\n"
        "static const char WEB_UI_HTML[] PROGMEM = R\"RAW_UI(\n"
        + html
        + "\n)RAW_UI\";\n"
    )

    existing = ""
    if os.path.exists(header_path):
        with open(header_path, "r", encoding="utf-8") as f:
            existing = f.read()

    if existing != header:
        os.makedirs(os.path.dirname(header_path), exist_ok=True)
        with open(header_path, "w", encoding="utf-8") as f:
            f.write(header)

# Point test_* environments at test/ while keeping src/ as include path
if env["PIOENV"].startswith("test_"):
    env.Replace(PROJECT_SRC_DIR=os.path.join(project_dir, "test"))
