class ShaderLibrary:
    _shaders = {}

    @classmethod
    def register(cls, shader_cls):
        cls._shaders[shader_cls.__name__] = shader_cls
        print(f"register shader={shader_cls.__name__}")
