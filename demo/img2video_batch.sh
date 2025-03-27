for file in "${1:-.}"/*; do
    if [ -d "$file" ]; then
        cd "$file"
        echo ../$(basename "$file").mp4
        ls ./hmi/frame | wc -l
        ffmpeg -framerate 10 -pattern_type glob -i ./hmi/frame/"*.png" -c:v libx264 -crf 0 -preset veryslow -pix_fmt yuv420p ./hmi/output_lossless.mp4 -y
        ffmpeg -i ./hmi/output_lossless.mp4 -vf scale=1920:1080:flags=lanczos -c:v libx264 -profile:v high -level 4.2 -crf 18 -preset veryslow -pix_fmt yuv420p -c:a copy ../$(basename "$file").mp4 -y
        cd ..
    fi
done
