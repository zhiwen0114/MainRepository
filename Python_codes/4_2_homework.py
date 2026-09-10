# 上半部分：左上角直角 + 右上角直角（左右镜像）
for i in range(1, 10):
    count = 10 - i
    for c in range(1, 19):
        # 左上角
        if c <= count:
            j = c
            print(f"{i}x{j}={i*j:2d} ", end="")
        # 右上角（按左侧镜像，j 递减）
        elif c >= 19 - count:
            j = 19 - c
            print(f"{i}x{j}={i*j:2d} ", end="")
        # 挖空的菱形部分
        else:
            print(" " * 7, end="") #一个式子占七格，那么一个空白就是七格空格
    print()

# 下半部分：按上半部分倒序对应（上下镜像）
for i in range(9, 0, -1):
    count = 10 - i
    for c in range(1, 19):
        # 左下角
        if c <= count:
            j = c
            print(f"{i}x{j}={i*j:2d} ", end="")
        # 右下角（按左侧镜像，j 递减）
        elif c >= 19 - count:
            j = 19 - c
            print(f"{i}x{j}={i*j:2d} ", end="")
        # 挖空的菱形部分
        else:
            print(" " * 7, end="")
    print()
    