// SPDX-License-Identifier: Apache-2.0
//! Direct3D 11 off-screen renderer for the scene and the articulated model.
//! COM handles retain their resources. Graphics calls stay on the WinUI thread.
use crate::constants::{DotConstants, PartConstants, SceneConstants, SweptConstants};
use sweepersim_gui_shared::{
    brush_floor::{BrushFloor, Corner},
    chunks::Chunks,
    point_cloud::{self, PointCloud},
    robot_model::Image,
    scene_overlay::{self, Vertex},
};
use windows::Win32::{
    Foundation::{E_FAIL, E_INVALIDARG, HMODULE},
    Graphics::{
        Direct3D::{Fxc::*, *},
        Direct3D11::*,
        Dxgi::Common::*,
    },
};
use windows_core::{s, Error, Result, PCSTR};
const COLOR: DXGI_FORMAT = DXGI_FORMAT_B8G8R8A8_UNORM;
const DEPTH: DXGI_FORMAT = DXGI_FORMAT_D24_UNORM_S8_UINT;
/// Bytes of a vertex of a model: position, normal and place in its texture.
const STRIDE: u32 = 32;
/// The most vertices a mesh may have.
pub(crate) const MAX_VERTICES: usize = 5_100_000;
/// Bytes of a point of the cloud, and of a corner of what is drawn unlit.
const POINT: u32 = 16;
const LOOSE: u32 = size_of::<Vertex>() as u32;

pub struct Renderer {
    device: ID3D11Device,
    context: ID3D11DeviceContext,
    layout: ID3D11InputLayout,
    vertex: ID3D11VertexShader,
    pixel: ID3D11PixelShader,
    filter: ID3D11SamplerState,
    blend: ID3D11BlendState,
    raster: ID3D11RasterizerState,
    /// For a scene's drawing: no faces turned away, and no depth written by
    /// what is seen through.
    one_sided: ID3D11RasterizerState,
    depth_kept: ID3D11DepthStencilState,
    /// For what is see-through and painted once: the stencil counts the pixel.
    once: ID3D11DepthStencilState,
    scene_constants: ID3D11Buffer,
    part_constants: ID3D11Buffer,
    mesh: Option<Mesh>,
    robot: Option<Mesh>,
    target: Option<Target>,
    samples: u32,
    dots: Dots,
    floor: Floor,
    /// What is drawn unlit: its layout and vertex shader, the pixel shader of
    /// all that is unlit, and the buffer of what lies over a scene's mesh,
    /// which holds this many corners and is filled for each picture.
    loose_layout: ID3D11InputLayout,
    loose_vertex: ID3D11VertexShader,
    unlit: ID3D11PixelShader,
    loose: Option<(ID3D11Buffer, usize)>,
}
/// A vertex buffer for each chunk of a list that only grows, to which only what
/// is new is added.
#[derive(Default)]
struct Appended {
    /// Each chunk's buffer and the items in it.
    buffers: Vec<(ID3D11Buffer, usize)>,
    /// The list the buffers hold.
    began: u64,
}
impl Appended {
    fn take<T: Copy, const N: usize>(
        &mut self,
        device: &ID3D11Device,
        context: &ID3D11DeviceContext,
        list: &Chunks<T, N>,
    ) -> Result<()> {
        if self.began != list.began {
            self.buffers.iter_mut().for_each(|(_, held)| *held = 0);
            self.began = list.began;
        }
        let item = size_of::<T>();
        for (i, chunk) in list.parts.iter().enumerate() {
            if i == self.buffers.len() {
                let made = buffer(device, D3D11_BIND_VERTEX_BUFFER, N * item, None)?;
                self.buffers.push((made, 0));
            }
            let (buffer, held) = &mut self.buffers[i];
            if *held < chunk.len() {
                let part = D3D11_BOX {
                    left: (*held * item) as u32,
                    right: (chunk.len() * item) as u32,
                    bottom: 1,
                    back: 1,
                    ..Default::default()
                };
                let new = chunk[*held..].as_ptr().cast();
                unsafe { context.UpdateSubresource(&*buffer, 0, Some(&part), new, 0, 0) };
                *held = chunk.len();
            }
        }
        Ok(())
    }
}
/// The floor the brushes have swept: its three layers' corners.
struct Floor {
    constants: ID3D11Buffer,
    layout: ID3D11InputLayout,
    vertex: ID3D11VertexShader,
    layers: [Appended; 3],
    /// How each layer is drawn; none while the floor is not shown.
    looks: Option<[Look; 3]>,
}
struct Look {
    shown: usize,
    constants: SweptConstants,
    once: bool,
}
/// The point cloud: a buffer for each chunk of points, to which only what is
/// new is added, and a square on the screen for each point.
struct Dots {
    constants: ID3D11Buffer,
    layout: ID3D11InputLayout,
    vertex: ID3D11VertexShader,
    buffers: Appended,
    /// The size of a dot in pixels; none while the cloud is not shown.
    size: Option<f32>,
}
/// The indices of a model that are drawn alike.
pub(crate) struct Part {
    pub(crate) first_index: u32,
    pub(crate) index_count: u32,
    pub(crate) constants: PartConstants,
}
struct Mesh {
    vertex: ID3D11Buffer,
    count: u32,
    /// None for flat triangles: their corners are [`Vertex`], drawn unlit.
    index: Option<ID3D11Buffer>,
    parts: Vec<Part>,
    textures: Vec<ID3D11ShaderResourceView>,
}
struct Target {
    w: u32,
    h: u32,
    color: ID3D11Texture2D,
    view: ID3D11RenderTargetView,
    depth: ID3D11DepthStencilView,
    resolved: Option<ID3D11Texture2D>,
    staging: ID3D11Texture2D,
}

fn output<T>(init: impl FnOnce(*mut Option<T>) -> Result<()>) -> Result<T> {
    let mut value = None;
    init(&mut value)?;
    value.ok_or_else(|| Error::from_hresult(E_FAIL))
}
fn compile(entry: PCSTR, profile: PCSTR) -> Result<Vec<u8>> {
    const SOURCE: &[u8] = include_bytes!("stage.hlsl");
    unsafe {
        let blob = output(|out| {
            D3DCompile(
                SOURCE.as_ptr().cast(),
                SOURCE.len(),
                PCSTR::null(),
                None,
                None,
                entry,
                profile,
                D3DCOMPILE_OPTIMIZATION_LEVEL3,
                0,
                out,
                None,
            )
        })?;
        // The blob owns this range. Copy it before releasing the COM reference.
        Ok(
            std::slice::from_raw_parts(blob.GetBufferPointer().cast(), blob.GetBufferSize())
                .to_vec(),
        )
    }
}
fn device(driver: D3D_DRIVER_TYPE) -> Result<(ID3D11Device, ID3D11DeviceContext)> {
    let mut context = None;
    let device = output(|out| unsafe {
        D3D11CreateDevice(
            None,
            driver,
            HMODULE::default(),
            D3D11_CREATE_DEVICE_BGRA_SUPPORT,
            None,
            D3D11_SDK_VERSION,
            Some(out),
            None,
            Some(&mut context),
        )
    })?;
    Ok((device, context.ok_or_else(|| Error::from_hresult(E_FAIL))?))
}
/// A buffer that holds the constants `T`.
fn constant_buffer<T>(device: &ID3D11Device) -> Result<ID3D11Buffer> {
    buffer(device, D3D11_BIND_CONSTANT_BUFFER, size_of::<T>(), None)
}
fn buffer(
    device: &ID3D11Device,
    bind: D3D11_BIND_FLAG,
    size: usize,
    data: Option<&[u8]>,
) -> Result<ID3D11Buffer> {
    if size == 0 || size > u32::MAX as usize || data.is_some_and(|d| d.len() != size) {
        return Err(E_INVALIDARG.into());
    }
    let desc = D3D11_BUFFER_DESC {
        ByteWidth: size as u32,
        BindFlags: bind.0 as u32,
        Usage: if data.is_some() {
            D3D11_USAGE_IMMUTABLE
        } else {
            D3D11_USAGE_DEFAULT
        },
        ..Default::default()
    };
    let initial = data.map(|d| D3D11_SUBRESOURCE_DATA {
        pSysMem: d.as_ptr().cast(),
        ..Default::default()
    });
    output(|out| unsafe {
        device.CreateBuffer(&desc, initial.as_ref().map(std::ptr::from_ref), Some(out))
    })
}

impl Renderer {
    pub fn new() -> Result<Self> {
        let (device, context) =
            device(D3D_DRIVER_TYPE_HARDWARE).or_else(|_| device(D3D_DRIVER_TYPE_WARP))?;
        let samples = if [COLOR, DEPTH].iter().all(|&format| {
            unsafe { device.CheckMultisampleQualityLevels(format, 4) }.unwrap_or(0) > 0
        }) {
            4
        } else {
            1
        };
        let vs = compile(s!("vs"), s!("vs_4_0"))?;
        let ps = compile(s!("ps"), s!("ps_4_0"))?;
        let dots = compile(s!("dots"), s!("vs_4_0"))?;
        let loose = compile(s!("loose"), s!("vs_4_0"))?;
        let swept = compile(s!("swept"), s!("vs_4_0"))?;
        let unlit = compile(s!("unlit"), s!("ps_4_0"))?;
        let per_vertex = |attributes: [(PCSTR, DXGI_FORMAT, u32); 2]| {
            attributes.map(|(name, format, offset)| D3D11_INPUT_ELEMENT_DESC {
                SemanticName: name,
                Format: format,
                AlignedByteOffset: offset,
                InputSlotClass: D3D11_INPUT_PER_VERTEX_DATA,
                ..Default::default()
            })
        };
        let coloured = per_vertex([
            (s!("POSITION"), DXGI_FORMAT_R32G32B32_FLOAT, 0),
            (s!("COLOR"), DXGI_FORMAT_R8G8B8A8_UNORM, 12),
        ]);
        let corner = per_vertex([
            (s!("POSITION"), DXGI_FORMAT_R32G32B32_FLOAT, 0),
            (s!("TEXCOORD"), DXGI_FORMAT_R32G32_FLOAT, 12),
        ]);
        let point = [
            (s!("POSITION"), DXGI_FORMAT_R32G32B32_FLOAT, 0),
            (s!("BLENDINDICES"), DXGI_FORMAT_R32_UINT, 12),
        ]
        .map(|(name, format, offset)| D3D11_INPUT_ELEMENT_DESC {
            SemanticName: name,
            Format: format,
            AlignedByteOffset: offset,
            InputSlotClass: D3D11_INPUT_PER_INSTANCE_DATA,
            InstanceDataStepRate: 1,
            ..Default::default()
        });
        let attributes = [
            (s!("POSITION"), DXGI_FORMAT_R32G32B32_FLOAT, 0),
            (s!("NORMAL"), DXGI_FORMAT_R32G32B32_FLOAT, 12),
            (s!("TEXCOORD"), DXGI_FORMAT_R32G32_FLOAT, 24),
        ]
        .map(|(name, format, offset)| D3D11_INPUT_ELEMENT_DESC {
            SemanticName: name,
            Format: format,
            AlignedByteOffset: offset,
            InputSlotClass: D3D11_INPUT_PER_VERTEX_DATA,
            ..Default::default()
        });
        let sampler = D3D11_SAMPLER_DESC {
            Filter: D3D11_FILTER_MIN_MAG_MIP_LINEAR,
            AddressU: D3D11_TEXTURE_ADDRESS_CLAMP,
            AddressV: D3D11_TEXTURE_ADDRESS_CLAMP,
            AddressW: D3D11_TEXTURE_ADDRESS_CLAMP,
            MaxLOD: f32::MAX,
            ComparisonFunc: D3D11_COMPARISON_NEVER,
            ..Default::default()
        };
        let raster = D3D11_RASTERIZER_DESC {
            FillMode: D3D11_FILL_SOLID,
            CullMode: D3D11_CULL_NONE,
            DepthClipEnable: true.into(),
            MultisampleEnable: true.into(),
            ..Default::default()
        };
        let one_sided = D3D11_RASTERIZER_DESC {
            CullMode: D3D11_CULL_BACK,
            FrontCounterClockwise: true.into(),
            ..raster
        };
        let keep = D3D11_DEPTH_STENCILOP_DESC {
            StencilFailOp: D3D11_STENCIL_OP_KEEP,
            StencilDepthFailOp: D3D11_STENCIL_OP_KEEP,
            StencilPassOp: D3D11_STENCIL_OP_KEEP,
            StencilFunc: D3D11_COMPARISON_ALWAYS,
        };
        let depth_kept = D3D11_DEPTH_STENCIL_DESC {
            DepthEnable: true.into(),
            DepthWriteMask: D3D11_DEPTH_WRITE_MASK_ZERO,
            DepthFunc: D3D11_COMPARISON_LESS,
            FrontFace: keep,
            BackFace: keep,
            ..Default::default()
        };
        let first = D3D11_DEPTH_STENCILOP_DESC {
            StencilPassOp: D3D11_STENCIL_OP_INCR_SAT,
            StencilFunc: D3D11_COMPARISON_EQUAL,
            ..keep
        };
        let once = D3D11_DEPTH_STENCIL_DESC {
            StencilEnable: true.into(),
            StencilReadMask: 0xff,
            StencilWriteMask: 0xff,
            FrontFace: first,
            BackFace: first,
            ..depth_kept
        };
        let mut blend = D3D11_BLEND_DESC::default();
        blend.RenderTarget[0] = D3D11_RENDER_TARGET_BLEND_DESC {
            BlendEnable: true.into(),
            SrcBlend: D3D11_BLEND_SRC_ALPHA,
            DestBlend: D3D11_BLEND_INV_SRC_ALPHA,
            BlendOp: D3D11_BLEND_OP_ADD,
            SrcBlendAlpha: D3D11_BLEND_ONE,
            DestBlendAlpha: D3D11_BLEND_INV_SRC_ALPHA,
            BlendOpAlpha: D3D11_BLEND_OP_ADD,
            RenderTargetWriteMask: D3D11_COLOR_WRITE_ENABLE_ALL.0 as u8,
        };
        unsafe {
            Ok(Self {
                vertex: output(|p| device.CreateVertexShader(&vs, None, Some(p)))?,
                pixel: output(|p| device.CreatePixelShader(&ps, None, Some(p)))?,
                layout: output(|p| device.CreateInputLayout(&attributes, &vs, Some(p)))?,
                filter: output(|p| device.CreateSamplerState(&sampler, Some(p)))?,
                blend: output(|p| device.CreateBlendState(&blend, Some(p)))?,
                raster: output(|p| device.CreateRasterizerState(&raster, Some(p)))?,
                one_sided: output(|p| device.CreateRasterizerState(&one_sided, Some(p)))?,
                depth_kept: output(|p| device.CreateDepthStencilState(&depth_kept, Some(p)))?,
                once: output(|p| device.CreateDepthStencilState(&once, Some(p)))?,
                scene_constants: constant_buffer::<SceneConstants>(&device)?,
                part_constants: constant_buffer::<PartConstants>(&device)?,
                dots: Dots {
                    constants: constant_buffer::<DotConstants>(&device)?,
                    vertex: output(|p| device.CreateVertexShader(&dots, None, Some(p)))?,
                    layout: output(|p| device.CreateInputLayout(&point, &dots, Some(p)))?,
                    buffers: Appended::default(),
                    size: None,
                },
                floor: Floor {
                    constants: constant_buffer::<SweptConstants>(&device)?,
                    vertex: output(|p| device.CreateVertexShader(&swept, None, Some(p)))?,
                    layout: output(|p| device.CreateInputLayout(&corner, &swept, Some(p)))?,
                    layers: Default::default(),
                    looks: None,
                },
                loose_vertex: output(|p| device.CreateVertexShader(&loose, None, Some(p)))?,
                loose_layout: output(|p| device.CreateInputLayout(&coloured, &loose, Some(p)))?,
                unlit: output(|p| device.CreatePixelShader(&unlit, None, Some(p)))?,
                loose: None,
                context,
                device,
                samples,
                mesh: None,
                robot: None,
                target: None,
            })
        }
    }

    fn image(&self, image: &Image) -> Result<ID3D11ShaderResourceView> {
        let (w, h) = (image.width, image.height);
        if w == 0 || h == 0 || w > 8192 || h > 8192 || image.pixels.len() != (w * h * 4) as usize {
            return Err(E_INVALIDARG.into());
        }
        unsafe {
            let desc = D3D11_TEXTURE2D_DESC {
                Width: w,
                Height: h,
                ArraySize: 1,
                SampleDesc: DXGI_SAMPLE_DESC {
                    Count: 1,
                    Quality: 0,
                },
                Format: DXGI_FORMAT_R8G8B8A8_UNORM,
                MiscFlags: D3D11_RESOURCE_MISC_GENERATE_MIPS.0 as u32,
                BindFlags: (D3D11_BIND_RENDER_TARGET.0 | D3D11_BIND_SHADER_RESOURCE.0) as u32,
                ..Default::default()
            };
            let texture = output(|p| self.device.CreateTexture2D(&desc, None, Some(p)))?;
            self.context.UpdateSubresource(
                &texture,
                0,
                None,
                image.pixels.as_ptr().cast(),
                w * 4,
                0,
            );
            let view = output(|p| {
                self.device
                    .CreateShaderResourceView(&texture, None, Some(p))
            })?;
            self.context.GenerateMips(&view);
            Ok(view)
        }
    }
    pub fn upload(
        &mut self,
        data: &[u8],
        indices: &[u8],
        parts: Vec<Part>,
        images: &[&Image],
    ) -> Result<()> {
        self.mesh = Some(self.build(data, indices, parts, images)?);
        Ok(())
    }
    /// A mesh of flat triangles in their own colours.
    pub fn upload_flat(&mut self, vertices: &[Vertex]) -> Result<()> {
        if vertices.is_empty() || vertices.len() > MAX_VERTICES {
            return Err(E_INVALIDARG.into());
        }
        let data = scene_overlay::bytes(vertices);
        self.mesh = Some(Mesh {
            vertex: buffer(
                &self.device,
                D3D11_BIND_VERTEX_BUFFER,
                data.len(),
                Some(data),
            )?,
            count: vertices.len() as u32,
            index: None,
            parts: Vec::new(),
            textures: Vec::new(),
        });
        Ok(())
    }
    /// The articulated robot drawn into the scene.
    pub fn upload_robot(
        &mut self,
        data: &[u8],
        indices: &[u8],
        parts: Vec<Part>,
        images: &[&Image],
    ) -> Result<()> {
        self.robot = Some(self.build(data, indices, parts, images)?);
        Ok(())
    }
    fn build(
        &self,
        data: &[u8],
        indices: &[u8],
        parts: Vec<Part>,
        images: &[&Image],
    ) -> Result<Mesh> {
        let count = data.len() / STRIDE as usize;
        let n = indices.len() / 4;
        if count == 0
            || n == 0
            || count > MAX_VERTICES
            || data.len() != count * STRIDE as usize
            || n > 16_000_000
            || indices.len() != n * 4
            || parts.is_empty()
            || parts.len() > 100_000
            || parts.iter().any(|part| {
                let PartConstants { link, image, .. } = part.constants;
                link >= 32
                    || (part.first_index as usize + part.index_count as usize) > n
                    || part.index_count % 3 != 0
                    || image < -1
                    || (image >= 0 && image as usize >= images.len())
            })
            || indices
                .chunks_exact(4)
                .any(|bytes| u32::from_le_bytes(bytes.try_into().unwrap()) as usize >= count)
        {
            return Err(E_INVALIDARG.into());
        }
        let vertex = buffer(
            &self.device,
            D3D11_BIND_VERTEX_BUFFER,
            data.len(),
            Some(data),
        )?;
        let index = Some(buffer(
            &self.device,
            D3D11_BIND_INDEX_BUFFER,
            indices.len(),
            Some(indices),
        )?);
        let textures = images
            .iter()
            .map(|image| self.image(image))
            .collect::<Result<Vec<_>>>()?;
        Ok(Mesh {
            vertex,
            index,
            textures,
            parts,
            count: count as u32,
        })
    }

    fn resize(&mut self, w: u32, h: u32) -> Result<()> {
        if self.target.as_ref().is_some_and(|t| t.w == w && t.h == h) {
            return Ok(());
        }
        unsafe {
            self.context.OMSetRenderTargets(None, None);
            self.target = None;
            let make = |desc: &D3D11_TEXTURE2D_DESC| {
                output(|out| self.device.CreateTexture2D(desc, None, Some(out)))
            };
            let mut desc = D3D11_TEXTURE2D_DESC {
                Width: w,
                Height: h,
                ArraySize: 1,
                MipLevels: 1,
                Format: DEPTH,
                SampleDesc: DXGI_SAMPLE_DESC {
                    Count: self.samples,
                    Quality: 0,
                },
                BindFlags: D3D11_BIND_DEPTH_STENCIL.0 as u32,
                ..Default::default()
            };
            let z = make(&desc)?;
            let depth = output(|out| self.device.CreateDepthStencilView(&z, None, Some(out)))?;
            desc.Format = COLOR;
            desc.BindFlags = D3D11_BIND_RENDER_TARGET.0 as u32;
            let color = make(&desc)?;
            let view = output(|out| self.device.CreateRenderTargetView(&color, None, Some(out)))?;
            desc.SampleDesc.Count = 1;
            desc.BindFlags = 0;
            let resolved = if self.samples == 1 {
                None
            } else {
                Some(make(&desc)?)
            };
            desc.Usage = D3D11_USAGE_STAGING;
            desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ.0 as u32;
            let staging = make(&desc)?;
            self.target = Some(Target {
                w,
                h,
                color,
                view,
                depth,
                resolved,
                staging,
            });
        }
        Ok(())
    }

    /// The cloud that the next pictures show, with the size of its dots in
    /// pixels, or none.
    pub fn show_cloud(&mut self, cloud: Option<(&PointCloud, f32)>) -> Result<()> {
        self.dots.size = cloud.map(|(_, size)| size);
        let Some((cloud, _)) = cloud else {
            return Ok(());
        };
        let buffers = &mut self.dots.buffers;
        buffers.take(&self.device, &self.context, &cloud.points)
    }

    /// The floor the brushes have swept that the next pictures show, `px`
    /// metres being one pixel, or none.
    pub fn show_floor(
        &mut self,
        floor: Option<(&BrushFloor, f64)>,
        dark: bool,
        brushes: [bool; 2],
    ) -> Result<()> {
        self.floor.looks = None;
        let Some((floor, px)) = floor else {
            return Ok(());
        };
        let layers = floor.layers(px, dark, brushes);
        for (layer, buffers) in layers.iter().zip(&mut self.floor.layers) {
            buffers.take(&self.device, &self.context, layer.corners)?;
        }
        self.floor.looks = Some(layers.map(|layer| Look {
            shown: layer.shown,
            constants: SweptConstants {
                floor_colour: layer.colour,
                floor_grow: layer.grow,
                floor_fade: layer.fade,
                floor_unused: [0.; 2],
            },
            once: layer.once,
        }));
        Ok(())
    }

    /// Draw the groups of the main mesh that `shown` names.
    pub fn draw(
        &mut self,
        w: u32,
        h: u32,
        scene: &SceneConstants,
        shown: &[bool],
        pixels: &mut [u8],
    ) -> Result<()> {
        self.render(w, h, scene, shown, None, None, &[], pixels)
    }

    /// Draw the main mesh, then the robot with its own joints, then the floor
    /// of `show_floor` and loose triangles (`overlay`, unlit corners in the
    /// space of `scene`), all sharing one depth buffer so that each hides what
    /// lies behind it. `shown` says for
    /// each group of the main mesh, and `robot` for each of the robot's,
    /// whether it is drawn. A main mesh that is a scene's drawing names in
    /// `glass` its groups that are seen through: they are drawn last.
    #[allow(clippy::too_many_arguments)]
    pub fn render(
        &mut self,
        w: u32,
        h: u32,
        scene: &SceneConstants,
        shown: &[bool],
        glass: Option<&[bool]>,
        robot: Option<(&SceneConstants, &[bool])>,
        overlay: &[Vertex],
        pixels: &mut [u8],
    ) -> Result<()> {
        if w == 0 || h == 0 || w > 4096 || h > 4096 || pixels.len() != (w * h * 4) as usize {
            return Err(E_INVALIDARG.into());
        }
        self.resize(w, h)?;
        self.fill_loose(overlay)?;
        let target = self.target.as_ref().unwrap();
        let mesh = self
            .mesh
            .as_ref()
            .ok_or_else(|| Error::from_hresult(E_INVALIDARG))?;
        let robot = robot.zip(self.robot.as_ref());
        let c = &self.context;
        unsafe {
            self.write(&self.scene_constants, scene);
            c.OMSetRenderTargets(Some(&[Some(target.view.clone())]), &target.depth);
            c.ClearRenderTargetView(&target.view, &scene.background);
            c.ClearDepthStencilView(
                &target.depth,
                (D3D11_CLEAR_DEPTH.0 | D3D11_CLEAR_STENCIL.0) as u32,
                1.,
                0,
            );
            c.RSSetViewports(Some(&[D3D11_VIEWPORT {
                Width: w as f32,
                Height: h as f32,
                MaxDepth: 1.,
                ..Default::default()
            }]));
            c.RSSetState(&self.raster);
            c.IASetInputLayout(&self.layout);
            c.IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
            c.VSSetShader(&self.vertex, None);
            c.PSSetShader(&self.pixel, None);
            // In the order of the shader's registers.
            let buffers = [
                &self.scene_constants,
                &self.part_constants,
                &self.dots.constants,
                &self.floor.constants,
            ]
            .map(|buffer| Some(buffer.clone()));
            c.VSSetConstantBuffers(0, Some(&buffers));
            c.PSSetConstantBuffers(0, Some(&buffers));
            c.PSSetSamplers(0, Some(&[Some(self.filter.clone())]));
            c.OMSetBlendState(&self.blend, None, u32::MAX);
            if glass.is_some() {
                c.RSSetState(&self.one_sided);
            }
            self.pass(mesh, shown);
            c.RSSetState(&self.raster);
            if let Some(((joints, shown), mesh)) = robot {
                self.write(&self.scene_constants, joints);
                self.pass(mesh, shown);
            }
            self.write(&self.scene_constants, scene);
            self.sweeps();
            if let Some((buffer, _)) = self.loose.as_ref().filter(|_| !overlay.is_empty()) {
                self.plain(buffer, overlay.len() as u32);
            }
            if let Some(size) = self.dots.size {
                self.points(size * 2. / w as f32, size * 2. / h as f32);
            }
            if let Some(glass) = glass {
                c.RSSetState(&self.one_sided);
                c.OMSetDepthStencilState(&self.depth_kept, 0);
                self.pass(mesh, glass);
                c.OMSetDepthStencilState(None, 0);
            }
            if let Some(resolved) = &target.resolved {
                c.ResolveSubresource(resolved, 0, &target.color, 0, COLOR);
            }
            c.CopyResource(
                &target.staging,
                target.resolved.as_ref().unwrap_or(&target.color),
            );
            let mut map = D3D11_MAPPED_SUBRESOURCE::default();
            c.Map(&target.staging, 0, D3D11_MAP_READ, 0, Some(&mut map))?;
            // D3D supplies h rows with driver-specific pitch. Copy only initialized BGRA bytes.
            let stride = w as usize * 4;
            if map.pData.is_null() || (map.RowPitch as usize) < stride {
                c.Unmap(&target.staging, 0);
                return Err(E_FAIL.into());
            }
            for (row, dst) in pixels.chunks_exact_mut(stride).enumerate() {
                let src = map.pData.cast::<u8>().add(row * map.RowPitch as usize);
                std::ptr::copy_nonoverlapping(src, dst.as_mut_ptr(), stride);
            }
            c.Unmap(&target.staging, 0);
        }
        Ok(())
    }

    /// Puts `overlay` in the buffer kept for it, a larger one if need be.
    fn fill_loose(&mut self, overlay: &[Vertex]) -> Result<()> {
        if overlay.is_empty() {
            return Ok(());
        }
        if self
            .loose
            .as_ref()
            .is_none_or(|(_, room)| *room < overlay.len())
        {
            let room = overlay.len().next_power_of_two();
            let size = room * LOOSE as usize;
            let made = buffer(&self.device, D3D11_BIND_VERTEX_BUFFER, size, None)?;
            self.loose = Some((made, room));
        }
        let (made, _) = self.loose.as_ref().expect("just made");
        let part = D3D11_BOX {
            right: std::mem::size_of_val(overlay) as u32,
            bottom: 1,
            back: 1,
            ..Default::default()
        };
        let data = overlay.as_ptr().cast();
        unsafe {
            self.context
                .UpdateSubresource(made, 0, Some(&part), data, 0, 0)
        };
        Ok(())
    }

    /// The cloud's dots, `across` by `down` in clip space; leaves the pipeline
    /// as it found it.
    ///
    /// # Safety
    /// The pipeline state of `render` must be bound.
    unsafe fn points(&self, across: f32, down: f32) {
        let c = &self.context;
        let [echo, mirrored] = point_cloud::colours();
        let constants = DotConstants {
            echo_colour: [echo[0], echo[1], echo[2], 1.],
            mirrored_colour: mirrored,
            dot_nearer: point_cloud::NEARER,
            dot_size: [across, down],
            dot_unused: [0.; 2],
        };
        self.write(&self.dots.constants, &constants);
        c.IASetInputLayout(&self.dots.layout);
        c.IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLESTRIP);
        c.VSSetShader(&self.dots.vertex, None);
        c.PSSetShader(&self.unlit, None);
        for (buffer, held) in &self.dots.buffers.buffers {
            if *held > 0 {
                c.IASetVertexBuffers(0, 1, Some(&Some(buffer.clone())), Some(&POINT), Some(&0));
                c.DrawInstanced(4, *held as u32, 0, 0);
            }
        }
        c.IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        self.lit();
    }

    /// The floor of `show_floor`, a chunk at a time; a see-through layer paints
    /// each pixel once, which the stencil counts, and writes no depth. Leaves
    /// the pipeline as it found it.
    ///
    /// # Safety
    /// The pipeline state of `render` must be bound.
    unsafe fn sweeps(&self) {
        let c = &self.context;
        let Some(looks) = &self.floor.looks else {
            return;
        };
        c.IASetInputLayout(&self.floor.layout);
        c.VSSetShader(&self.floor.vertex, None);
        c.PSSetShader(&self.unlit, None);
        let stride = size_of::<Corner>() as u32;
        for (look, layer) in looks.iter().zip(&self.floor.layers) {
            c.OMSetDepthStencilState(look.once.then_some(&self.once), 0);
            self.write(&self.floor.constants, &look.constants);
            let mut left = look.shown;
            for (buffer, held) in &layer.buffers {
                let count = left.min(*held);
                if count == 0 {
                    break;
                }
                left -= count;
                c.IASetVertexBuffers(0, 1, Some(&Some(buffer.clone())), Some(&stride), Some(&0));
                c.Draw(count as u32, 0);
            }
        }
        c.OMSetDepthStencilState(None, 0);
        self.lit();
    }

    /// `count` unlit corners of `buffer`; leaves the pipeline as it found it.
    ///
    /// # Safety
    /// The pipeline state of `render` must be bound.
    unsafe fn plain(&self, buffer: &ID3D11Buffer, count: u32) {
        let c = &self.context;
        c.IASetInputLayout(&self.loose_layout);
        c.VSSetShader(&self.loose_vertex, None);
        c.PSSetShader(&self.unlit, None);
        c.IASetVertexBuffers(0, 1, Some(&Some(buffer.clone())), Some(&LOOSE), Some(&0));
        c.Draw(count, 0);
        self.lit();
    }

    /// Back to the meshes' layout and shaders.
    unsafe fn lit(&self) {
        let c = &self.context;
        c.IASetInputLayout(&self.layout);
        c.VSSetShader(&self.vertex, None);
        c.PSSetShader(&self.pixel, None);
    }

    /// # Safety
    /// `buffer` was made for a `T`.
    unsafe fn write<T>(&self, buffer: &ID3D11Buffer, constants: &T) {
        let constants = std::ptr::from_ref(constants).cast();
        self.context
            .UpdateSubresource(buffer, 0, None, constants, 0, 0);
    }

    /// # Safety
    /// The pipeline state of `render` must be bound.
    unsafe fn pass(&self, mesh: &Mesh, shown: &[bool]) {
        let c = &self.context;
        let Some(index) = &mesh.index else {
            return self.plain(&mesh.vertex, mesh.count);
        };
        c.IASetVertexBuffers(
            0,
            1,
            Some(&Some(mesh.vertex.clone())),
            Some(&STRIDE),
            Some(&0),
        );
        c.IASetIndexBuffer(index, DXGI_FORMAT_R32_UINT, 0);
        for (part, _) in mesh.parts.iter().zip(shown).filter(|(_, &shown)| shown) {
            self.write(&self.part_constants, &part.constants);
            let image = mesh.textures.get(part.constants.image as usize).cloned();
            c.PSSetShaderResources(0, Some(&[image]));
            c.DrawIndexed(part.index_count, part.first_index, 0);
        }
    }
}
