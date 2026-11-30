num_std = int(input("Enter No: students : "))
students = ()
for i in range (0,num_std):
    students += (str(input("Enter name of student No: "+str(i+1)+" : ")),)
status = ("present","absent")
print(status[input("Enter name of the student to be checked : ") in students])