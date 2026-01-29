n = int(input('Enter an integer : '))
print(n)
if(n%2 == 0 ): m = 0
if(n%2 == 1 ): m = 1
while(1):
    if (n % 2 == 0): m = 0
    if (n % 2 == 1): m = 1
    if(m == 1):
        n = 3*n +1
        print(n)
    if(m == 0):
        n=n/2
        print(n)
    if(n == 1):
        print(n)
        break

