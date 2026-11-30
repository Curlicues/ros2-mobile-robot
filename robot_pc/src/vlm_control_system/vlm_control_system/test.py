from openai import OpenAI
import base64

def encode_image(image_path):
    with open(image_path, "rb") as image_file:
        return base64.b64encode(image_file.read()).decode("utf-8")


# Path to your image
image_path = "photo.jpg"

# Getting the Base64 string
base64_image = encode_image(image_path)

client = OpenAI(base_url="http://localhost:9931/v1", api_key="required-but-ignored")

completion = client.chat.completions.create(
    model="qwen3-vl-8b-instruct", # llama-server ignores this and uses the loaded model anyway
    messages=[
            {
                "role": "system",
                "content": "Give a simple 1-2 words answer without explanations."
            },
            {
            "role": "user", 
            "content": [
                {
                    "type": "image_url",
                    # Fix: Wrap the data URI string inside a dictionary with the 'url' key
                    "image_url": {
                        "url": f"data:image/jpeg;base64,{base64_image}"
                    }
                },
                {
                    "type": "text", 
                    "text": "What is this?"
                },
            ]
        }]
)

# completion = client.chat.completions.create(
#     model="qwen3-vl-235b-a22b-Instruct",
#     messages=[{"role": "user", "content": [
#         {"type": "image_url",
#          "image_url": {f"data:image/jpeg;base64,{base64_image}"}
#         },
#         {"type": "text", "text": "What is this?"},
#     ]}]
# )
#print(completion.model_dump_json())
print(completion.choices[0].message.content)
