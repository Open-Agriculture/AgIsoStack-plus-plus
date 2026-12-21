# Examples

This directory contains examples of how to use the AgIsoStack library.

## Building all examples

The examples here can all be built simultaneously from the top level directory of the repository:

```bash
cmake -S . -B build -DBUILD_EXAMPLES=ON
cmake --build build
```

Building examples does not install them by default. To include them in the
library install, enable both options:

```bash
cmake -S . -B build -DBUILD_EXAMPLES=ON -DINSTALL_EXAMPLES=ON
cmake --build build
cmake --install build --prefix "$PWD/install"
```

Each executable and its object pool, if any, go in
`${CMAKE_INSTALL_LIBEXECDIR}/agisostack-examples/<target>/` (normally under
`libexec`). Run examples that load pools from their own directory, for example
`cd install/libexec/agisostack-examples/SeederExample && ./SeederExample`.
CAN examples still require the appropriate driver and hardware.

Packaging tools can stage the install with
`DESTDIR="$PWD/staging" cmake --install build --prefix /usr`.

## Building a single example

Another approach, more akin to how most consumers would use the library, is to install the AgIsoStack first.
And then, use a call to `find_package()` to find this installation.

First, from the top level directory, build AgIsoStack-plus-plus normally

```bash
cmake -S . -B build 
cmake --build build
```

We install it to a known location, here we use `install` folder relative to the root of the repository as an example.

```bash
cmake --install build --prefix install
```

Now, build an example of your choosing, here we use the `diagnostic protocol` as an example, but any of the examples will work. Note that we need to tell CMake where to find the installed package, which is two directories up from the example directory. Hence, the `../../install` argument to `CMAKE_PREFIX_PATH`.

```bash
cd examples/diagnostic_protocol
cmake -S . -B build -DCMAKE_PREFIX_PATH=../../install
cmake --build build
```

For a standalone build, add `-DINSTALL_EXAMPLES=ON` to the configure command
above to opt into the same layout, then run
`cmake --install build --prefix "$PWD/example-install"`.

Then, run the example. The name of the executable will be different depending on which example you built.

```bash
./build/DiagnosticProtocolExample
```
