#!/usr/bin/env python3
import tkinter as tk

def show_value(value):
    label.config(text=f"Slider Value: {value}")

root = tk.Tk()
root.title("Slider Example")

# Create a Tkinter scale widget (slider)
slider = tk.Scale(root, from_=0, to=100, orient='horizontal', command=show_value)
slider.pack()

print(slider)

# Create a label to display the slider value
label = tk.Label(root, text="Slider Value: 0")
label.pack()
print(label)
root.mainloop()
