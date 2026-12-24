from pathlib import Path
root = Path(__file__).resolve().parents[1]
shell = (root/'tools/tuner_shell.html').read_text()
shell = shell.replace('/*ENGINE*/', (root/'tools/tuner_engine.js').read_text())
shell = shell.replace('/*UI*/', (root/'tools/tuner_ui.js').read_text())
(root/'tuner.html').write_text(shell)
print(root/'tuner.html')
