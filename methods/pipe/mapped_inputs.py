"""Owned read-only NPY mappings using public mmap/NumPy APIs only.

A batch must release all ndarray references before close(). A retained view or
BufferError is fatal for that worker; no result is published. On an evaluation
exception the worker exits, allowing the OS to release mappings safely.
"""
import mmap
from pathlib import Path
import weakref
import numpy as np


class MappingCleanupError(RuntimeError):
    pass


def _close_mapping(mapping):
    mapping.close()


class ReadOnlyNpyMaps:
    def __init__(self,paths):
        self.arrays=[];self._mappings=[];self._array_refs=[];self.closed=False
        for name in paths:
            with Path(name).open('rb') as handle:
                version=np.lib.format.read_magic(handle)
                if version==(1,0):shape,fortran,dtype=np.lib.format.read_array_header_1_0(handle)
                elif version==(2,0):shape,fortran,dtype=np.lib.format.read_array_header_2_0(handle)
                else:raise ValueError('unsupported numeric NPY version')
                if dtype.hasobject:raise ValueError('object arrays are not allowed in scoring mappings')
                offset=handle.tell();size=Path(name).stat().st_size
                required=offset+int(np.prod(shape))*dtype.itemsize
                if required!=size:raise ValueError('NPY size/header mismatch')
                mapping=mmap.mmap(handle.fileno(),length=0,access=mmap.ACCESS_READ)
            self._mappings.append(mapping)
            array=np.ndarray(shape=shape,dtype=dtype,buffer=mapping,offset=offset,order='F' if fortran else 'C')
            array.setflags(write=False)
            self.arrays.append(array);self._array_refs.append(weakref.ref(array))
        self.readonly_verified=all(not a.flags.writeable for a in self.arrays)

    def close(self):
        if self.closed:return
        self.arrays.clear()
        if any(ref() is not None for ref in self._array_refs):
            raise MappingCleanupError('provider retained a mapped-array reference; reject batch and exit worker')
        errors=[]
        for mapping in self._mappings:
            try:_close_mapping(mapping)
            except BufferError as exc:errors.append('BufferError: '+str(exc))
        if errors:
            raise MappingCleanupError('read-only mapping close failed: '+'; '.join(errors))
        self._mappings.clear();self.closed=True
