PYTHON  ?= python3
MAP     ?= maps/hard/03_ultimate_challenge.txt
ARGS    ?=

.PHONY: install run visual debug clean lint lint-strict test bench

install:
	$(PYTHON) -m pip install -r requirements.txt

run:
	$(PYTHON) fly_in.py $(MAP) $(ARGS)

visual:
	$(PYTHON) fly_in.py $(MAP) --visual --delay 0.3 $(ARGS)

debug:
	$(PYTHON) -m pdb fly_in.py $(MAP) $(ARGS)

clean:
	find . -type d \( -name "__pycache__" -o -name ".mypy_cache" -o -name ".pytest_cache" \) -prune -exec rm -rf {} +
	find . -type f -name "*.pyc" -delete

lint:
	flake8 .
	mypy . --warn-return-any --warn-unused-ignores --ignore-missing-imports --disallow-untyped-defs --check-untyped-defs

lint-strict:
	flake8 .
	mypy . --strict

test:
	$(PYTHON) -m pytest -q

bench:
	$(PYTHON) benchmark.py
