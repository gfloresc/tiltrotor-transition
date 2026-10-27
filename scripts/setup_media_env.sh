#!/usr/bin/env bash
# Environment of the supplementary video: .venv-media with Kokoro text-to-speech (kokoro-onnx, Apache-2.0; model
# Kokoro-82M, Apache-2.0) for the narration, and the Carlito font (SIL OFL, metric clone of Calibri) for the text.
# Runs offline on the CPU once installed; no system packages needed.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"

python3 -m venv "$ROOT/.venv-media"
"$ROOT/.venv-media/bin/pip" install --upgrade pip
"$ROOT/.venv-media/bin/pip" install -r "$ROOT/requirements-media.txt"

DEST="$ROOT/third_party/kokoro"
URL="https://github.com/thewh1teagle/kokoro-onnx/releases/download/model-files-v1.0"
mkdir -p "$DEST"
for f in kokoro-v1.0.onnx voices-v1.0.bin; do
	[ -f "$DEST/$f" ] || curl -sSL -o "$DEST/$f" "$URL/$f"
done
(cd "$DEST" && sha256sum -c - <<'SUM'
7d5df8ecf7d4b1878015a32686053fd0eebe2bc377234608764cc0ef3636a6c5  kokoro-v1.0.onnx
bca610b8308e8d99f32e6fe4197e7ec01679264efed0cac9140fe9c29f1fbf7d  voices-v1.0.bin
SUM
)

DEST="$ROOT/third_party/fonts/carlito"
URL="https://github.com/google/fonts/raw/main/ofl/carlito"
mkdir -p "$DEST"
for f in Carlito-Regular.ttf Carlito-Bold.ttf Carlito-Italic.ttf Carlito-BoldItalic.ttf OFL.txt; do
	[ -f "$DEST/$f" ] || curl -sSL -o "$DEST/$f" "$URL/$f"
done
(cd "$DEST" && sha256sum -c - <<'SUM'
f6418f708baede9789daef5d458c0f53d2a888af9820e8062934e504fedc6595  Carlito-Regular.ttf
bb5d20f79b82599ec72983597437373a80f2d2085fa91fc144fd74e876a594db  Carlito-Bold.ttf
0b019225e58d702bfedcbd35c21696769f8ee115cb6343f84c2f240312450d1c  Carlito-Italic.ttf
b32928186c119599e03ca6a1ffc680fdcb7fac95772f4b95d989cf6cd3861517  Carlito-BoldItalic.ttf
SUM
)
# Logos of the institutions of the authors (title and last slides), PNG renderings from Wikimedia Commons
DEST="$ROOT/third_party/logos"
URL="https://upload.wikimedia.org/wikipedia/commons/thumb"
mkdir -p "$DEST"
while read -r name path file; do
	[ -f "$DEST/$name.png" ] || curl -sSL -A "Mozilla/5.0 (supplementary video)" -o "$DEST/$name.png" "$URL/$path/$file/1920px-$file.png"
done <<'LOGOS'
tamiu 6/6c Texas_A%26M_International_University_logo.svg
vt 8/8f Virginia_Tech_logo.svg
guelph d/d4 UofGLogo.png
utd 9/98 Ut_dallas_univ_wordmark.svg
LOGOS
echo "OK: .venv-media, the Kokoro model in third_party/kokoro, the Carlito font in third_party/fonts and the logos in third_party/logos"
