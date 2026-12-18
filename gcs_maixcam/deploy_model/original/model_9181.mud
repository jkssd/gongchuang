
[basic]
type = axmodel
model_npu = model_9181_npu.axmodel
model_vnpu = model_9181_vnpu.axmodel

[extra]
model_type = yolo11
type=detector
input_type = rgb

input_cache = true
output_cache = true
input_cache_flush = false
output_cache_inval = true

labels = circle1, circle2, circle3, red, yellow, dblue, green, black, lblue, cirred, ciryel, cirdbl, cirgre, cirbla, cirlbl
mean = 0, 0, 0
scale = 0.00392156862745098, 0.00392156862745098, 0.00392156862745098

