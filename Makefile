.PHONY: build run demo viewer test clean
build:
	python3 -m py_compile src/*.py
run:
	python3 src/main.py
demo:
	python3 src/main.py --demo
viewer:
	python3 src/viewer.py
test:
	python3 tests/run_tests.py
clean:
	rm -rf src/__pycache__ tests/__pycache__
