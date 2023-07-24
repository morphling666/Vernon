#version 330 core
uniform vec3 ka;
uniform vec3 kd;
uniform vec3 lightDir;
uniform vec3 cameraPos;

in highp vec3 outNormal;
in highp vec3 outPos;
out vec4 FragColor;

vec3 blinnPhong() {
    vec3 light_dir_norm = normalize(-lightDir);
    vec3 radiance = vec3(0.8);
    light_dir_norm = normalize(-lightDir);
    vec3 color = kd;
    // diffuse color
    vec3 pos_normal = outNormal;
    // vec3 pos_normal = outNormal;
    float diff = max(dot(light_dir_norm, pos_normal), 0);
    // color is like kd
    vec3 Ld = color * radiance * diff;

    vec3 view_norm = normalize(cameraPos - outPos);
    vec3 middle = normalize(view_norm + light_dir_norm);
    vec3 La = 0.1 * ka * color;
    vec3 res_color = Ld + La;
    res_color = pow(res_color / (res_color + vec3(1.0)), vec3(1.0 / 2.2));

    return res_color;
}

void main()
{
    //FragColor = vec4(0.5f, 0.5f, 0.5f, 1.0f);
    FragColor = vec4(blinnPhong(), 1.0f);
}
