import onnx
import math

model = onnx.load("../simulation/BEST_WALK_ONNX_2.onnx")

for node in model.graph.node:
    print(node.op_type, node.name)

total = 0

for tensor in model.graph.initializer:
    count = math.prod(tensor.dims)
    total += count

    print(list(tensor.dims), count)

print("Total parameters:", total)