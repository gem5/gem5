# Installing SST

The links to download SST source code are available at
<http://sst-simulator.org/SSTPages/SSTMainDownloads/>.
This guide uses SST Core and SST Elements 16.1.0. Set `$SST_CORE_HOME` to
the absolute path where both packages will be installed.

## SST-Core

### Downloading the SST-Core Source Code

```sh
wget https://github.com/sstsimulator/sst-core/releases/download/v16.1.0_Final/sstcore-16.1.0.tar.gz
tar xzf sstcore-16.1.0.tar.gz
```

### Installing SST-Core

```sh
cd sstcore-16.1.0
./configure --prefix=$SST_CORE_HOME --with-python=/usr/bin/python3-config \
            --disable-mpi # optional, used when MPI is not available.
make all -j$(nproc)
make install
```

Update `PATH`,

```sh
export PATH=$SST_CORE_HOME/bin:$PATH
```

## SST-Elements

### Downloading the SST-Elements Source Code

```sh
wget https://github.com/sstsimulator/sst-elements/releases/download/v16.1.0_Final/sstelements-16.1.0.tar.gz
tar xzf sstelements-16.1.0.tar.gz
```

### Installing SST-Elements

```sh
cd sst-elements-library-16.1.0
./configure --prefix=$SST_CORE_HOME --with-python=/usr/bin/python3-config \
            --with-sst-core=$SST_CORE_HOME
make all -j$(nproc)
make install
```

Set `PKG_CONFIG_PATH` so that `pkg-config` can find `SST-16.1.0.pc`.

```sh
export PKG_CONFIG_PATH="$SST_CORE_HOME/lib/pkgconfig:${PKG_CONFIG_PATH}"
```

### Building gem5 library

At the root of the gem5 folder, you need to compile gem5 as a library. This
varies  dependent on which OS you are using. If you're using Linux, then
execute the following:
```sh
scons build/RISCV/libgem5_opt.so -j $(nproc) --without-tcmalloc --duplicate-sources
```
In case you're using Mac, then type the following:
```sh
scons build/RISCV/libgem5_opt.dylib -j $(nproc) --without-tcmalloc --duplicate-sources
```

**Note:**
* `--without-tcmalloc` is required to avoid a conflict with SST's malloc.
* `--duplicate-sources` is required as the compilation of SST depends on sources to be present in the "build" directory.
* The Mac version was tested on a Macbook Air with M2 processor.

### Compiling the SST integration

Go to the SST directory in the gem5 repo.
```sh
cd ext/sst
```
Depending on your OS, you need to copy the correct `Makefile.xxx` file to
`Makefile`.
```sh
cp Makefile.xxx Makefile    # linux or mac
make -j4
```
The make file is hardcoded to RISC-V. IN the case you wish to compile to ARM,
edit the Makefile or pass `ARCH=RISCV` to `ARCH=ARM` while compiling.
### Running an example simulation

See `README.md`
