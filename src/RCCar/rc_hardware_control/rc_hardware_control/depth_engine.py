"""Runs an exported depth model: TensorRT on the car, ONNX Runtime on a PC without one.

The TensorRT engine is built from model.onnx the first time (minutes on the Jetson) and kept
beside it. An engine only works with the TensorRT version and GPU it was built with, so its
file is named after the version and the model, and any other is ignored.

Both answer run(tensor) -> (h, w) float32.
"""
import ctypes
import hashlib

import numpy as np

TO_GPU, TO_HOST = 1, 2


class Cuda:
    """The few CUDA runtime calls this needs, so the node does not load PyTorch for them."""

    def __init__(self):
        for name in ('libcudart.so.12', 'libcudart.so'):
            try:
                self._lib = ctypes.CDLL(name)
                break
            except OSError as error:
                reason = error
        else:
            raise RuntimeError(f'no CUDA runtime here: {reason}')
        self._lib.cudaGetErrorString.restype = ctypes.c_char_p
        stream = ctypes.c_void_p()
        self._call('cudaStreamCreate', ctypes.byref(stream))
        self.stream = stream.value

    def _call(self, name, *arguments):
        code = getattr(self._lib, name)(*arguments)
        if code:
            raise RuntimeError(f'{name}: {self._lib.cudaGetErrorString(code).decode()}')

    def allocate(self, size):
        pointer = ctypes.c_void_p()
        self._call('cudaMalloc', ctypes.byref(pointer), ctypes.c_size_t(size))
        return pointer.value

    def copy(self, to, source, size, kind):
        self._call('cudaMemcpy', ctypes.c_void_p(to), ctypes.c_void_p(source), ctypes.c_size_t(size),
                   ctypes.c_int(kind))

    def wait(self):
        self._call('cudaStreamSynchronize', ctypes.c_void_p(self.stream))


class TensorRt:
    def __init__(self, spec, log=print):
        import tensorrt as trt
        self._trt, self._logger = trt, trt.Logger(trt.Logger.WARNING)
        self._cuda = Cuda()
        digest = hashlib.sha256(spec.onnx.read_bytes()).hexdigest()[:10]
        path = spec.folder / f'model-{digest}-trt{trt.__version__}-fp16.engine'
        if path.exists():
            data = path.read_bytes()
        else:
            log(f'building {path.name}: several minutes, this once')
            data = self._build(spec.onnx.read_bytes())
            partial = path.with_suffix('.partial')
            partial.write_bytes(data)
            partial.rename(path)
        self._engine = trt.Runtime(self._logger).deserialize_cuda_engine(data)
        if self._engine is None:
            raise RuntimeError(f'TensorRT cannot load {path}: delete it to build it again')
        self._context = self._engine.create_execution_context()
        self._input = np.zeros((1, 3, spec.height, spec.width), np.float32)
        self._output = np.zeros((1, spec.height, spec.width), np.float32)
        for name, array in (('image', self._input), ('depth', self._output)):
            shape = tuple(self._engine.get_tensor_shape(name))
            if shape != array.shape:
                raise RuntimeError(f'model.onnx has {name} {shape}, model.json says {array.shape}')
        self._gpu_input = self._cuda.allocate(self._input.nbytes)
        self._gpu_output = self._cuda.allocate(self._output.nbytes)
        self._context.set_tensor_address('image', self._gpu_input)
        self._context.set_tensor_address('depth', self._gpu_output)

    def _build(self, onnx):
        trt = self._trt
        builder = trt.Builder(self._logger)
        network = builder.create_network()
        parser = trt.OnnxParser(network, self._logger)
        if not parser.parse(onnx):
            errors = '; '.join(str(parser.get_error(i)) for i in range(parser.num_errors))
            raise RuntimeError(f'TensorRT cannot read model.onnx: {errors}')
        config = builder.create_builder_config()
        config.set_flag(trt.BuilderFlag.FP16)
        data = builder.build_serialized_network(network, config)
        if data is None:
            raise RuntimeError('TensorRT could not build the engine: see its messages above')
        return bytes(data)

    def run(self, tensor):
        self._input[...] = tensor
        self._cuda.copy(self._gpu_input, self._input.ctypes.data, self._input.nbytes, TO_GPU)
        if not self._context.execute_async_v3(self._cuda.stream):
            raise RuntimeError('TensorRT could not run the model')
        self._cuda.wait()
        self._cuda.copy(self._output.ctypes.data, self._gpu_output, self._output.nbytes, TO_HOST)
        return self._output[0].copy()


class OnnxRuntime:
    def __init__(self, spec, log=print):
        import onnxruntime
        self._session = onnxruntime.InferenceSession(str(spec.onnx), providers=['CPUExecutionProvider'])

    def run(self, tensor):
        return self._session.run(['depth'], {'image': tensor})[0][0]


RUNTIMES = {'tensorrt': TensorRt, 'onnxruntime': OnnxRuntime}
