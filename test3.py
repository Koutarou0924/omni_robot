a = 1
b = 1

def calculate(a: float, b: float):
    c = a + b
    return c

def main1():
    try:
        c = calculate(a, b)
        print(f"Calculation result: {c}")
    except Exception as e:
        print(f"Calculation error: {e}")
        input("Enter to exit")

def main2():
    while True:
        commands = input("\ncommands> ")

        if commands == "r":
            print("Your command is r.")
            return

        parts = commands.split(",")

        if parts[0] == "r":
            print("Your commands are r and more.")
            return

def main3():
    try: 
        while True:
            a = input("\na = ")

            if a == "q":
                return
            
            float(a)
            print("Success.")

    except Exception as e:
        print(f"Value error: {e}")

def main4():
    a = [1,1,1]
    [a[i] for i in range(3)]

if __name__ == "__main__":
    main4()