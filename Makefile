.PHONY: all clean test host-test
HOST_CC ?= cc

all:
	$(MAKE) -C src/qnx all

test:
	$(MAKE) -C src/qnx test

host-test:
	$(MAKE) -C src/qnx host-test HOST_CC="$(HOST_CC)"

clean:
	$(MAKE) -C src/qnx clean
