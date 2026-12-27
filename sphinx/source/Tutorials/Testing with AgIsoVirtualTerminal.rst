.. _TestingWithAgIsoVirtualTerminal:

Testing with AgIsoVirtualTerminal
==================================

.. contents:: Contents
   :depth: 2
   :local:

You don't need a tractor or a commercial terminal to see your object pool on a screen.
`AgIsoVirtualTerminal <https://github.com/Open-Agriculture/AgIsoVirtualTerminal>`_ is a free and open source Virtual Terminal (VT) server for the PC, built on AgIsoStack++ itself.
It runs on Windows, Linux, and macOS, and there is an experimental Android app.

In this tutorial, we'll run it on the same bus as the seeder example, first without any CAN hardware, and then with it.

.. note::

	AgIsoVirtualTerminal is experimental, and doesn't support every VT feature. Its `README <https://github.com/Open-Agriculture/AgIsoVirtualTerminal#project-status>`_ lists what is missing.
	Test your implement on the terminals your users have, too.

Install The Terminal
---------------------

Download the file for your system from the `releases page <https://github.com/Open-Agriculture/AgIsoVirtualTerminal/releases/latest>`_ and install it.
On Linux, there is a .deb package for Ubuntu and an AppImage for most other distributions.

Test Without CAN Hardware
--------------------------

The terminal and your program are two separate programs, so they need a CAN bus that both can reach.
Without an adapter, that has to be a virtual one.

Linux
^^^^^^

Linux has virtual CAN interfaces built in. Create one:

.. code-block:: bash

	sudo modprobe vcan
	sudo ip link add vcan0 type vcan
	sudo ip link set vcan0 up

Build the examples, and start the seeder in its own folder, so that it finds its object pool:

.. code-block:: bash

	cmake -S . -B build -DBUILD_EXAMPLES=ON
	cmake --build build --target SeederExample
	cd build/examples/seeder_example
	./SeederExample --interface vcan0

In the terminal, pick :code:`vcan0` in "Configure > Configure CAN Hardware", then start it with "Control > Start/Stop".

Windows
^^^^^^^^

Windows has no virtual CAN interface of its own, but there are two ways to add one:

* **Kvaser virtual channels** come with the free `Kvaser driver <https://www.kvaser.com/download/>`_. The two virtual channels are on the same bus, so the terminal uses one and your program the other. Build with :code:`-DCAN_DRIVER=WindowsKvaserCANlib`, and use :code:`--driver kvaser --interface <channel number>`.
* **A CAN bus over TCP**, such as `can-tcp-hub <https://github.com/gunicsba/can-tcp-hub>`_. Any number of programs can connect to it with the Proemion CANlink driver.

With the hub running, build and start the seeder like this:

.. code-block:: bash

	cmake -S . -B build -DBUILD_EXAMPLES=ON -DCAN_DRIVER=ProemionCANlink
	cmake --build build --config Release --target SeederExample
	cd build/examples/seeder_example/Release
	./SeederExample --driver proemion --interface 127.0.0.1:30001

In the terminal, pick "Proemion CANlink" in "Configure > Configure CAN Hardware" and enter :code:`127.0.0.1:30000`, then start it with "Control > Start/Stop".

Test With CAN Hardware
-----------------------

If your program runs on an ECU, or you want to test on a real bus, connect the PC to the bus with a CAN adapter.
Pick the adapter in "Configure > Configure CAN Hardware". The `Getting Started <https://github.com/Open-Agriculture/AgIsoVirtualTerminal#getting-started>`_ section of the terminal lists the ones it supports on each system.

An ISOBUS network runs at 250 kbit/s and needs a 120 ohm termination at both ends.

.. warning::

	Do this on a test bench. Don't connect a program you are still developing to a machine that can move.

What You Should See
--------------------

After a few seconds, your implement appears in the column on the left of the terminal. If there is more than one, click the one you want to see.

The seeder example shows an alarm at first, because it needs a machine speed message and nothing on the bus sends one. That means it works: the object pool was uploaded, and the terminal shows it.

If Something Doesn't Work
--------------------------

* **Nothing appears:** check that both programs are on the same bus, and that your program looks for a partner with the Virtual Terminal function code, as in :doc:`Virtual Terminal Basics <Virtual Terminal Basics>`.
* **The terminal warns that it rejected the object pool:** the log says why. "Troubleshooting > Generate Diagnostic Package" collects the logs, the settings, and the stored object pools in one .zip file.
* **You changed the object pool, but still see the old one:** the terminal may have loaded the version it stored earlier. Give the pool a new version label when you change it.
* **You think the terminal is wrong:** please `open an issue <https://github.com/Open-Agriculture/AgIsoVirtualTerminal/issues>`_ and attach the diagnostic package.
