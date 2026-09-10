#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>

#pragma pack(push, 1)
typedef struct {
    uint16_t bfType;      // "BM"
    uint32_t bfSize;
    uint16_t bfReserved1;
    uint16_t bfReserved2;
    uint32_t bfOffBits;
} BMPHeader;

typedef struct {
    uint32_t biSize;
    int32_t  biWidth;
    int32_t  biHeight;
    uint16_t biPlanes;
    uint16_t biBitCount;
    uint32_t biCompression;
    uint32_t biSizeImage;
    int32_t  biXPelsPerMeter;
    int32_t  biYPelsPerMeter;
    uint32_t biClrUsed;
    uint32_t biClrImportant;
} BMPInfoHeader;
#pragma pack(pop)

uint16_t rgb24_to_rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

int main(int argc, char *argv[]) {
    if (argc != 2) {
        printf("Usage: %s input.bmp\n", argv[0]);
        return 1;
    }

    const char *filename = argv[1];
    FILE *fp = fopen(filename, "rb");
    if (!fp) {
        perror("fopen");
        return 1;
    }

    BMPHeader header;
    BMPInfoHeader info;
    fread(&header, sizeof(header), 1, fp);
    fread(&info, sizeof(info), 1, fp);

    if (header.bfType != 0x4D42 || info.biBitCount != 24 || info.biCompression != 0) {
        fprintf(stderr, "Only uncompressed 24-bit BMP is supported.\n");
        fclose(fp);
        return 1;
    }

    int width = info.biWidth;
    int height = info.biHeight;
    int row_padded = (width * 3 + 3) & ~3;

    uint8_t *bmp_data = malloc(row_padded * height);
    fseek(fp, header.bfOffBits, SEEK_SET);
    fread(bmp_data, row_padded, height, fp);
    fclose(fp);

    printf("// RGB565 image generated from %s\n", filename);
    printf("// Resolution: %dx%d\n", width, height);
    printf("const uint16_t image[%d] = {\n", width * height);

    for (int y = 0; y < height; y++) {
        uint8_t *row = bmp_data + (height - 1 - y) * row_padded;  // ⬅ BMP 从底往顶
        printf("    ");
        for (int x = 0; x < width; x++) {
            uint8_t b = row[x * 3 + 0];
            uint8_t g = row[x * 3 + 1];
            uint8_t r = row[x * 3 + 2];
            uint16_t rgb565 = rgb24_to_rgb565(r, g, b);
            printf("0x%04X, ", rgb565);
        }
        printf("\n");
    }

    printf("};\n");
    free(bmp_data);
    return 0;
}
