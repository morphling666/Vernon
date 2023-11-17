from sympy import *

# x = Symbol('x')
# expr = x * x + x + 2* x
# print(type(x))
# print(type(expr))
# print(type(expr * x))

class MemoryAlgo:
    def __init__(self, mem):
        self.mem = mem
        self.cache_update = self.default_cache_update
    
    def default_cache_update(self, reads, writes):
        for tensor in reads + writes:
            self.mem[tensor[0]] = tensor[1]

def access(algo, reads, writes):
    algo.cache_update(reads, writes)

if __name__ == "__main__":
    mem = {}
    obj = MemoryAlgo(mem)
    reads = []
    writes = []
    reads.append(['tensor0', 10])
    writes.append(['tensor1', 10])
    # def specific_update(reads, writes):
    #     for tensor in writes:
    #         obj.mem[tensor[0]] = tensor[1]
    
    # obj.cache_update = specific_update
    access(obj, reads, writes)
    print(obj.mem)

