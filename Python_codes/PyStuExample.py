print("I'm coming , Pyhton!")
print("Let's learn Python by examples!\n")

# 1) 变量 + 基本类型
name = "Tom"
age = 18
height = 1.75
is_student = True

print("1) 变量和类型")
print("name =", name, type(name))
print("age =", age, type(age))
print("height =", height, type(height))
print("is_student =", is_student, type(is_student))
print("-" * 40)

# 2) 字符串
print("2) 字符串")
msg = "hello python"
print("原始:", msg)
print("大写:", msg.upper())
print("替换:", msg.replace("python", "world"))
print("切片(前5个):", msg[:5])
print("-" * 40)

# 3) 运算符
print("3) 运算符")
a, b = 10, 3
print("a + b =", a + b)
print("a - b =", a - b)
print("a * b =", a * b)
print("a / b =", a / b)
print("a // b =", a // b)
print("a % b =", a % b)
print("a ** b =", a ** b)
print("-" * 40)

# 4) 条件判断
print("4) 条件判断")
score = 86
if score >= 90:
    print("A")
elif score >= 80:
    print("B")
else:
    print("Keep going!")
print("-" * 40)

# 5) 循环
print("5) 循环")
print("for循环:")
for i in range(1, 4):
    print("i =", i)

print("while循环:")
n = 3
while n > 0:
    print("n =", n)
    n -= 1
print("-" * 40)

# 6) 列表 / 元组 / 集合 / 字典
print("6) 常用容器")
nums = [1, 2, 3]
nums.append(4)
print("列表:", nums)

point = (10, 20)
print("元组:", point)

tags = {"python", "code", "python"}
print("集合(自动去重):", tags)

user = {"name": "Alice", "age": 20}
user["city"] = "Beijing"
print("字典:", user)
print("-" * 40)

# 7) 函数
print("7) 函数")

def add(x, y):
    return x + y

def greet(who="friend"):
    print(f"Hi, {who}!")

print("add(2, 5) =", add(2, 5))
greet()
greet("Python Learner")
print("-" * 40)

# 8) 异常处理
print("8) 异常处理")
try:
    x = 10 / 0
except ZeroDivisionError as e:
    print("捕获异常:", e)
finally:
    print("finally: 不管是否报错都会执行")
print("-" * 40)

# 9) 类与对象（面向对象）
print("9) 类与对象")

class Dog:
    def __init__(self, name):
        self.name = name

    def bark(self):
        print(f"{self.name}: wang wang!")

dog1 = Dog("Lucky")
dog1.bark()
print("-" * 40)

# 10) 列表推导式
print("10) 列表推导式")
squares = [x * x for x in range(6)]
print("0~5 的平方:", squares)
print("-" * 40)

print("Done! 你已经跑完一份 Python 基础语法示例啦 🚀")
