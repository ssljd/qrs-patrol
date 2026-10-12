PYTHON ?= python3
QRS := PYTHONPATH=src $(PYTHON) -m qrs_patrol

.PHONY: smoke train eval system fault report test

smoke:
	$(QRS) smoke
train:
	$(QRS) train
eval:
	$(QRS) eval
system:
	$(QRS) system
fault:
	$(QRS) fault
report:
	$(QRS) report
test:
	PYTHONPATH=src $(PYTHON) -m unittest discover -s tests -v
